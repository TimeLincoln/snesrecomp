/* fx3_shapes: the FX3 instruction shape table, derived from MesenCE's rules. See fx3_shapes.h. No game data, no code from MesenCE: the
 * accounting below is MesenCE's observable timing behavior written as item lists, citing nesdev-org/MesenCE 7756516 Core/SNES/Coprocessors/GSU. */
#include "fx3_shapes.h"
#include "fx3_dev_timing.h"

#include <stdlib.h>
#include <string.h>

const ChipClockRatio fx3_shape_ratio = { 1u, 4u };   /* Gsu.cpp:113-119: multiplier x4; Gsu.cpp:129: target = master clock * multiplier */

/* ---- one entry's items ---- */
typedef struct { SfxItem *it; unsigned n; } Out;
static void put(Out *o, unsigned kind, unsigned clocks) { o->it[o->n++] = (SfxItem){ (uint8_t)kind, (uint8_t)clocks, 0, 0, 0 }; }

typedef struct { Out o; unsigned c, h, fetch, pix, d14, planes; int filled; } Ctx;

/* Gsu.cpp:347 ReadProgramByte (and :311 InitProgramCache on a miss) */
static void f_fetch(Ctx *x) {
  switch (x->fetch) {
  case SFX_FETCH_HIT: put(&x->o, SFX_I_STEP, x->h); break;
  case SFX_FETCH_FILL:
    if (!x->filled) {
      put(&x->o, SFX_I_SYNC_ROM, 0);                                  /* Gsu.cpp:316 WaitRomOperation */
      for (int i = 0; i < 16; i++) put(&x->o, SFX_I_MEM_ROM_READ, 0); /* :325 the 16 bytes */
      put(&x->o, SFX_I_STEP, 16 * x->c);                              /* :327 */
      x->filled = 1;
    }
    put(&x->o, SFX_I_STEP, x->h);                                     /* :356 the hit step after the fill */
    break;
  case SFX_FETCH_ROM: put(&x->o, SFX_I_SYNC_ROM, 0); put(&x->o, SFX_I_STEP, x->c); put(&x->o, SFX_I_MEM_ROM_READ, 0); break;   /* :361-368 */
  default: put(&x->o, SFX_I_SYNC_RAM, 0); put(&x->o, SFX_I_STEP, x->c); put(&x->o, SFX_I_MEM_RAM_READ, 0); break;                /* :363-368 */
  }
}
static void f_write_reg(Ctx *x, unsigned reg) { if (reg == 14) put(&x->o, FX3_I_SET_ROM, x->c); }   /* Gsu.cpp:386-388 */
static void f_write_dest(Ctx *x) { if (x->d14) put(&x->o, FX3_I_SET_ROM, x->c); }
static void f_ram_read(Ctx *x) { put(&x->o, SFX_I_SYNC_RAM, 0); put(&x->o, SFX_I_MEM_RAM_READ, 0); }          /* Gsu.cpp:460-464 */
static void f_ram_write(Ctx *x) { put(&x->o, SFX_I_SYNC_RAM, 0); put(&x->o, FX3_I_SET_RAM, x->c); }          /* Gsu.cpp:467-474 */
/* Gsu.Instructions.cpp:702-732 WritePixelCache: per plane, a read step first when the cache is partial, then the write step */
static void f_flush(Ctx *x, int full) {
  for (unsigned i = 0; i < x->planes; i++) {
    if (!full) { put(&x->o, SFX_I_STEP, x->c); put(&x->o, SFX_I_MEM_RAM_READ, 0); }
    put(&x->o, SFX_I_STEP, x->c); put(&x->o, SFX_I_MEM_RAM_WRITE, 0);
  }
}

static void build(int gsu, unsigned op, unsigned alt, unsigned clsr, unsigned ms0, unsigned md, unsigned extras, SfxItem *buf, unsigned *n, unsigned *fixed) {
  Ctx x; memset(&x, 0, sizeof x);
  x.o.it = buf; x.c = clsr ? 5 : 6; x.h = clsr ? 1 : 2;
  x.fetch = extras & 3; x.pix = (extras >> 2) & 3; x.d14 = (extras >> 4) & 1;
  const unsigned bpre = (extras >> 5) & 1, a1 = alt & 1, a2 = (alt >> 1) & 1, nn = op & 15;
  static const uint8_t planes[4] = { 2, 4, 4, 8 };   /* Gsu.cpp:598-605 */
  x.planes = planes[md & 3];
  f_fetch(&x);   /* ReadOpCode at the start of every instruction */
  if (op == 0x00 || op == 0x01 || op == 0x02) { /* STOP, NOP, CACHE */ }
  else if (op >= 0x05 && op <= 0x0F) f_fetch(&x);                                  /* branch operand */
  else if (op == 0x03 || op == 0x04) f_write_dest(&x);
  else if (op >= 0x10 && op <= 0x1F) { if (bpre) f_write_reg(&x, nn); }           /* MOVE */
  else if (op >= 0x20 && op <= 0x2F) { }
  else if (op >= 0x30 && op <= 0x3B) { f_ram_write(&x); if (!a1) f_ram_write(&x); }
  else if (op >= 0x3C && op <= 0x3F) { }
  else if (op >= 0x40 && op <= 0x4B) { f_ram_read(&x); if (!a1) f_ram_read(&x); f_write_dest(&x); }
  else if (op == 0x4C) {
    const int full_sec = x.pix == SFX_PIX_FLUSH_FULL;
    if (a1) {   /* RPIX: secondary then primary cache, then the plane reads */
      if (x.pix == SFX_PIX_FLUSH_FULL) { f_flush(&x, 1); f_flush(&x, 0); }
      else if (x.pix == SFX_PIX_FLUSH_PARTIAL || x.pix == SFX_PIX_FILLS) { f_flush(&x, 0); f_flush(&x, 0); }
      for (unsigned i = 0; i < x.planes; i++) { put(&x.o, SFX_I_MEM_RAM_READ, 0); put(&x.o, SFX_I_STEP, x.c); }   /* :649 */
      f_write_dest(&x);
    } else {    /* PLOT */
      if (x.pix != SFX_PIX_NONE) f_flush(&x, full_sec);   /* the secondary cache is written when the primary moves or fills */
    }
  }
  else if (op == 0x4D || op == 0x4F) f_write_dest(&x);
  else if (op == 0x4E) { }
  else if (op >= 0x50 && op <= 0x5F) f_write_dest(&x);
  else if (op >= 0x60 && op <= 0x6F) { if (!(a2 && a1)) f_write_dest(&x); }
  else if (op == 0x70) { if (gsu) f_write_dest(&x); }                               /* MERGE: FX3 firmware command, no step (Gsu.Instructions.cpp:215); non-FX3: WriteDestReg of the merged value (:207-208) */
  else if (op >= 0x71 && op <= 0x7F) f_write_dest(&x);
  else if (op >= 0x80 && op <= 0x8F) { f_write_dest(&x); put(&x.o, SFX_I_STEP, ms0 ? 1 : 2); }          /* :307 */
  else if (op == 0x90) { f_ram_write(&x); f_ram_write(&x); }
  else if (op >= 0x91 && op <= 0x94) { }
  else if (op >= 0x95 && op <= 0x97) f_write_dest(&x);
  else if (op >= 0x98 && op <= 0x9D) { }
  else if (op == 0x9E) f_write_dest(&x);
  else if (op == 0x9F) { f_write_dest(&x); put(&x.o, SFX_I_STEP, (ms0 ? 3 : 7) * (clsr ? 1 : 2)); }   /* :327 */
  else if (op >= 0xA0 && op <= 0xAF) {
    f_fetch(&x);
    if (a1) { f_ram_read(&x); f_ram_read(&x); f_write_reg(&x, nn); }
    else if (a2) { f_ram_write(&x); f_ram_write(&x); }
    else f_write_reg(&x, nn);
  }
  else if (op >= 0xB0 && op <= 0xBF) { if (bpre) f_write_dest(&x); }              /* MOVES */
  else if (op >= 0xC0 && op <= 0xCF) f_write_dest(&x);
  else if (op >= 0xD0 && op <= 0xDE) f_write_reg(&x, nn);
  else if (op == 0xDF) { put(&x.o, !a2 ? SFX_I_SYNC_ROM : !a1 ? SFX_I_SYNC_RAM : SFX_I_SYNC_ROM, 0); }   /* GETC / RAMB / ROMB */
  else if (op >= 0xE0 && op <= 0xEE) f_write_reg(&x, nn);
  else if (op == 0xEF) { put(&x.o, SFX_I_SYNC_ROM, 0); f_write_dest(&x); }
  else {                                                                            /* 0xF0-0xFF */
    f_fetch(&x); f_fetch(&x);
    if (a1) { f_ram_read(&x); f_ram_read(&x); f_write_reg(&x, nn); }
    else if (a2) { f_ram_write(&x); f_ram_write(&x); }
    else f_write_reg(&x, nn);
  }
  unsigned f = 0; for (unsigned i = 0; i < x.o.n; i++) if (buf[i].kind == SFX_I_STEP) f += buf[i].clocks;
  *n = x.o.n; *fixed = f;
}

/* ---- the table ---- */
static uint64_t hash_shape(const SfxItem *it, unsigned n) {
  uint64_t h = CHIP_FNV_INIT;
  for (unsigned i = 0; i < n; i++) { h = chip_fnv(h, it[i].kind, 1); h = chip_fnv(h, it[i].clocks, 1); }
  return h;
}
uint64_t fx3_shape_table_hash_ratio(const Fx3ShapeTable *t, const ChipClockRatio *ratio) {
  uint64_t h = CHIP_FNV_INIT;
  h = chip_fnv(h, ratio->master_num, 8); h = chip_fnv(h, ratio->master_den, 8);   /* the ratio is part of the table */
  uint64_t *sh = malloc(sizeof(uint64_t) * (t->nshape ? t->nshape : 1));
  for (unsigned i = 0; i < t->nshape; i++) sh[i] = hash_shape(&t->pool[t->shape[i].first], t->shape[i].n);
  for (uint32_t k = 0; k < FX3_KEYS; k++) for (unsigned x = 0; x < FX3_EXTRAS; x++) h = chip_fnv(h, sh[t->index[k][x]], 8);
  free(sh);
  return h;
}
uint64_t fx3_shape_table_hash(const Fx3ShapeTable *t) { return fx3_shape_table_hash_ratio(t, &fx3_shape_ratio); }

/* Step edge rows of every shape (fx3_shapes.h). */
static void build_edges(Fx3ShapeTable *t) {
  unsigned rows = 0;
  for (unsigned i = 0; i < t->nshape; i++) { unsigned steps = 0; for (unsigned j = 0; j < t->shape[i].n; j++) steps += t->pool[t->shape[i].first + j].kind == SFX_I_STEP; rows += 1 + steps; }
  t->edge = malloc(sizeof(QmEdge) * (rows ? rows : 1)); t->edge_first = malloc(sizeof(uint32_t) * (t->nshape ? t->nshape : 1)); t->edge_n = malloc(sizeof(uint16_t) * (t->nshape ? t->nshape : 1));
  uint32_t at = 0;
  for (unsigned i = 0; i < t->nshape; i++) {
    const Fx3Shape *s = &t->shape[i];
    t->edge_first[i] = at;
    t->edge[at++] = (QmEdge){ 0, QM_ANY_EVENT, 0, QM_EDGE_MEMBER_END };
    unsigned cum = 0, ne = 1;
    for (unsigned j = 0; j < s->n; j++) {
      const SfxItem *it = &t->pool[s->first + j];
      if (it->kind != SFX_I_STEP) continue;
      cum += it->clocks;
      if (cum < s->fixed_total) { t->edge[at++] = (QmEdge){ cum, 0, 0, QM_EDGE_RUNTIME }; ne++; }
    }
    t->edge_n[i] = (uint16_t)ne;
  }
}
uint64_t fx3_shape_edges_hash(const Fx3ShapeTable *t) {
  uint64_t h = CHIP_FNV_INIT;
  for (unsigned i = 0; i < t->nshape; i++) {
    h = chip_fnv(h, t->edge_n[i], 2);
    for (unsigned e = 0; e < t->edge_n[i]; e++) { const QmEdge *q = &t->edge[t->edge_first[i] + e]; h = chip_fnv(h, q->offset, 4); h = chip_fnv(h, q->cut_mask, 8); h = chip_fnv(h, q->back, 4); h = chip_fnv(h, q->flags, 4); }
  }
  return h;
}

#define HT_BITS 17
static Fx3ShapeTable *table_build(int gsu) {
  Fx3ShapeTable *t = calloc(1, sizeof *t);
  const unsigned pool_max = 1u << 21;
  t->pool = malloc(sizeof(SfxItem) * pool_max); t->shape = malloc(sizeof(Fx3Shape) * 65535);
  int32_t *ht = malloc(sizeof(int32_t) << HT_BITS);
  for (unsigned i = 0; i < (1u << HT_BITS); i++) ht[i] = -1;
  SfxItem buf[200];
  for (uint32_t key = 0; key < FX3_KEYS; key++)
    for (unsigned x = 0; x < FX3_EXTRAS; x++) {
      unsigned n, fixed;
      build(gsu, key & 255, (key >> 8) & 3, (key >> 10) & 1, (key >> 11) & 1, key >> 12, x, buf, &n, &fixed);
      const uint64_t h = hash_shape(buf, n);
      unsigned slot = (unsigned)(h >> 20) & ((1u << HT_BITS) - 1);
      int id = -1;
      for (; ht[slot] >= 0; slot = (slot + 1) & ((1u << HT_BITS) - 1)) {
        const Fx3Shape *e = &t->shape[ht[slot]];
        if (e->n == n && !memcmp(&t->pool[e->first], buf, n * sizeof(SfxItem))) { id = ht[slot]; break; }
      }
      if (id < 0) {
        if (t->npool + n > pool_max || t->nshape >= 65535) { free(ht); free(t->pool); free(t->shape); free(t); return NULL; }
        Fx3Shape s = { t->npool, (uint16_t)n, (uint16_t)fixed };
        memcpy(&t->pool[t->npool], buf, n * sizeof(SfxItem)); t->npool += n;
        id = (int)t->nshape; t->shape[t->nshape++] = s; ht[slot] = id;
      }
      t->index[key][x] = (uint16_t)id;
    }
  free(ht);
  build_edges(t);
  t->hash = gsu ? 0 : fx3_shape_table_hash(t);   /* the non-FX3 table is hashed by its owner with its own ratio */
  return t;
}
Fx3ShapeTable *fx3_shape_table_build_variant(int non_fx3) { return table_build(non_fx3); }

static Fx3ShapeTable *g_table;
const Fx3ShapeTable *fx3_shape_table(void) { if (!g_table) g_table = table_build(0); return g_table; }
const Fx3Shape *fx3_shape_lookup(const Fx3ShapeTable *t, uint32_t key, unsigned extras) {
  return key >= FX3_KEYS || extras >= FX3_EXTRAS ? NULL : &t->shape[t->index[key][extras]];
}
const SfxItem *fx3_shape_items(const Fx3ShapeTable *t, const Fx3Shape *s) { return &t->pool[s->first]; }

/* MesenCE's Step() (Gsu.h:72-92) applied to the items: every step drains both delays; a delay reaching zero performs its access. */
unsigned fx3_shape_eval(const Fx3ShapeTable *t, const Fx3Shape *s, unsigned rom_rem, unsigned ram_rem, SfxItem *out, unsigned cap,
                        unsigned *total, unsigned *rom_after, unsigned *ram_after) {
  const SfxItem *it = &t->pool[s->first];
  unsigned n = 0, tot = 0, rom = rom_rem, ram = ram_rem;
#define EMIT(k, c) do { if (n < cap) out[n] = (SfxItem){ (uint8_t)(k), (uint8_t)(c), 0, 0, 0 }; n++; } while (0)
#define STEP(c) do { const unsigned _c = (c); EMIT(SFX_I_STEP, _c); tot += _c; \
    if (rom) { rom -= _c < rom ? _c : rom; if (!rom) EMIT(SFX_I_MEM_ROM_READ, 0); } \
    if (ram) { ram -= _c < ram ? _c : ram; if (!ram) EMIT(SFX_I_MEM_RAM_WRITE, 0); } } while (0)
  for (unsigned i = 0; i < s->n; i++) {
    switch (it[i].kind) {
    case SFX_I_STEP: STEP(it[i].clocks); break;
    case SFX_I_SYNC_ROM: if (rom) STEP(rom); break;
    case SFX_I_SYNC_RAM: if (ram) STEP(ram); break;
    case FX3_I_SET_ROM: rom = it[i].clocks; break;
    case FX3_I_SET_RAM: ram = it[i].clocks; break;
    default: EMIT(it[i].kind, 0); break;
    }
  }
#undef STEP
#undef EMIT
  *total = tot; *rom_after = rom; *ram_after = ram;
  return n < cap ? n : cap;
}

/* ---- descriptor (one for both references: MesenCE is the single source) ---- */
const QmEdge *fx3_shape_edges(const void *table, uint32_t key, unsigned extras, unsigned *n) {
  const Fx3ShapeTable *t = table;
  if (key >= FX3_KEYS || extras >= FX3_EXTRAS) return NULL;
  const unsigned i = t->index[key][extras];
  *n = t->edge_n[i];
  return &t->edge[t->edge_first[i]];
}
static const void *desc_lookup(const void *table, uint32_t key, unsigned extras) { return fx3_shape_lookup(table, key, extras); }
static uint32_t desc_length(const void *table, uint32_t key, unsigned extras) {
  const Fx3Shape *s = fx3_shape_lookup(table, key, extras);
  return s ? (uint32_t)chip_to_master_floor(&fx3_shape_ratio, s->fixed_total) : 0;   /* the chip convention; the exact length is fixed_total units */
}
static QmShapeTable g_desc;
const QmShapeTable *fx3_shape_descriptor(void) {
  const Fx3ShapeTable *t = fx3_shape_table();
  if (t && !g_desc.name) g_desc = (QmShapeTable){ "fx3", QM_SHAPE_INSN, FX3_KEYS, t->hash, t, desc_lookup, fx3_shape_edges, desc_length, NULL };
  return &g_desc;
}

/* ---- the model: differences from the parent "gsu", by name ---- */
#define MC "MesenCE 7756516 Core/SNES/Coprocessors/GSU/"
static const Fx3Override k_over[] = {
  { "FX3_CLOCK_X4", FX3_OV_TIMING, "every GSU clock unit is 1/4 master clock (x4 on top of the configured GSU speed, default 100%)", MC "Gsu.cpp:113-119,129" },
  { "FX3_STOP_R15_ZERO", FX3_OV_BEHAVIOR, "STOP sets R15 to 0 so the S-CPU can poll it; the STOP's own R15 increment is skipped", MC "Gsu.Instructions.cpp:7-11; spec 2.3" },
  { "FX3_R15_READ_WHILE_RUNNING", FX3_OV_BEHAVIOR, "R15 ($301E/$301F) is readable while the FX runs; other registers read 0 except SFR and VCR", MC "Gsu.cpp:492-497; spec 2.2" },
  { "FX3_VCR_52", FX3_OV_BEHAVIOR, "the version register reads $52 (the Super FX reads $04)", MC "Gsu.cpp:519; spec 2.5" },
  { "FX3_MERGE_FIRMWARE_COMMANDS", FX3_OV_BEHAVIOR, "MERGE ($70) runs the firmware command numbered by R0 instead of merging R7/R8; no clock is charged, flags are not set; any other number is a no-op", MC "Gsu.Instructions.cpp:205-218,779-790; spec 5" },
  { "FX3_MERGE_C2P_NOP", FX3_OV_BEHAVIOR, "commands 0, 1, 2 (chunky to planar, thirds A, B, C) do nothing under emulation", MC "GsuTypes.h:104-117, Gsu.Instructions.cpp:781-789; spec 5" },
  { "FX3_MERGE_CLEAR_A", FX3_OV_BEHAVIOR, "command 3: clear third A: 9 columns (0-8) x 18 rows of 64-byte characters at GSU RAM $10000 + row*64 + col*1280 set to the fixed pattern", MC "Gsu.Instructions.cpp:746-777,782" },
  { "FX3_MERGE_CLEAR_B", FX3_OV_BEHAVIOR, "command 4: clear third B (columns 9-17)", MC "Gsu.Instructions.cpp:746-777,783" },
  { "FX3_MERGE_CLEAR_C", FX3_OV_BEHAVIOR, "command 5: clear third C (columns 18-26)", MC "Gsu.Instructions.cpp:746-777,784" },
  { "FX3_ROM_RANGE_3MIB", FX3_OV_BEHAVIOR, "the FX sees ROM in banks $00-$6F (3 MiB); program banks up to $6F fetch from ROM, $70+ from RAM (Super FX: $5F)", MC "Gsu.cpp:54-65,99,360; spec 1.3" },
  { "FX3_CPU_NO_RON_RAN_CONFLICT", FX3_OV_BEHAVIOR, "the S-CPU reads ROM and RAM at all times: no GsuRomHandler/GsuRamHandler, no pseudo-ROM values, no blocked RAM writes; the FX and the S-CPU access them simultaneously", MC "Gsu.cpp:38-52,56-65; spec 1.1" },
  { "FX3_GSU_STILL_WAITS_RON_RAN", FX3_OV_BEHAVIOR, "MesenCE still stalls the FX while SCMR RON (ROM) or RAN (RAM) is clear, until the S-CPU sets it; the spec is silent whether hardware does", MC "Gsu.cpp:425-441,598-617" },
  { "FX3_MEMORY_MAP", FX3_OV_BEHAVIOR, "S-CPU: $00-$3F/$80-$BF upper halves ROM, $40-$6F and $C0-$FF 64 KiB ROM banks, $70-$71 FX RAM; FX: $00-$3F both halves, $40-$6F, $70-$71", MC "Gsu.cpp:56-65,95-100; spec 6, 7" },
  { "FX3_REGISTERS_AT_7000", FX3_OV_BEHAVIOR, "registers at $7000-$7FFF of banks $00-$3F and $80-$BF (Super FX: $3000-$3FFF); $7100-$72FF the code cache", MC "Gsu.cpp:56-57,489-527; spec 2.1" },
  { "FX3_CART_TYPE_17_18", FX3_OV_BEHAVIOR, "header type $17 = FX3, $18 = FX3 with battery", MC "Gsu.h:180-181, BaseCartridge.cpp:231-233,541; spec 2.6" },
  { "MESENCE_MULT_EXTRA", FX3_OV_TIMING, "MULT/UMULT extra step is 2 units (1 with CFGR.MS0) regardless of CLSR; the Super FX core charges 1/2 by CLSR and only when MS0 is clear", MC "Gsu.Instructions.cpp:307" },
  { "MESENCE_FILL_THEN_HIT", FX3_OV_TIMING, "a cache line fill is followed by the cache-hit step of the byte (16*c + h); the Super FX core charges 16*c only", MC "Gsu.cpp:327,356" },
  { "MESENCE_FILL_WAITS_BUFFER", FX3_OV_TIMING, "a line fill first waits for the pending ROM buffer load (RAM unit when PBR is in RAM); the Super FX core does not", MC "Gsu.cpp:315-321" },
  { "MESENCE_R14_BUFFER_AT_WRITE", FX3_OV_TIMING, "the ROM buffer's busy time starts when R14 is written, inside the instruction, so a later step of the same instruction (MULT extra, LMULT) drains it; the Super FX core starts it after the instruction", MC "Gsu.cpp:382-392, Gsu.h:76-83" },
  { "MESENCE_REGS_READ_WHILE_RUNNING_NON_FX3", FX3_OV_BEHAVIOR, "for a non-FX3 GSU MesenCE does not restrict register reads while running (the condition ends in _isFx3 &&); our Super FX returns 0 as the manual says", MC "Gsu.cpp:492" },
  { "TABLE_NO_TRANSPARENT_PLOT", FX3_OV_COVERAGE, "a PLOT that draws nothing (transparent colour) charges only its fetch; the table models the drawing PLOT (as the Super FX table)", MC "Gsu.Instructions.cpp:667-671" },
  { "TABLE_NO_RAM_BANK_FILL", FX3_OV_COVERAGE, "a line fill from a RAM-bank program (PBR >= $70) syncs the RAM unit and reads RAM; the key has no PBR, the table models fills from ROM", MC "Gsu.cpp:315-321" },
  { "TABLE_NO_LINE_CROSSING_FETCH", FX3_OV_COVERAGE, "operand fetches that cross into the next 16-byte cache line (or out of the 512-byte cache) take their own source; the extras give one source per instruction", MC "Gsu.cpp:350-369" },
  { "TABLE_RON_RAN_STALL_NOT_TIMED", FX3_OV_COVERAGE, "the FX's stall while RON/RAN is clear lasts until the S-CPU writes SCMR: a wait, not a length", MC "Gsu.cpp:425-441" },
  { "HW_CHUNKY_FRAMEBUFFER", FX3_OV_HARDWARE, "hardware keeps an internal chunky (1 byte/pixel) frame buffer; emulation keeps planar RAM", "FX3.pdf section 1 (hardware item 1)" },
  { "HW_FAST_PLOT", FX3_OV_HARDWARE, "PLOT writes the frame buffer directly at high speed; emulation charges the plane accesses", "FX3.pdf section 1 (hardware item 2)" },
  { "HW_NO_FX_IRQ", FX3_OV_HARDWARE, "hardware raises no FX interrupt; emulation raises it at STOP (unless CFGR bit 7)", "FX3.pdf section 1 (hardware item 3), section 3; " MC "Gsu.Instructions.cpp:13-16" },
  { "HW_NO_DEFINED_CYCLE_TIMING", FX3_OV_HARDWARE, "an RP2350B at 150 MHz executes the GSU program with no defined cycle timing; the table is MesenCE's x4 model", "FX3.pdf section 4 (hardware); no timing in the spec" },
  { "HW_C2P_FIRMWARE", FX3_OV_HARDWARE, "chunky-to-planar firmware commands 0-2 do real work on hardware; Clear A/B/C are the same on both", "FX3.pdf section 5" },
};
const Fx3Override *fx3_overrides(unsigned *n) { if (n) *n = (unsigned)(sizeof k_over / sizeof *k_over); return k_over; }
const char *fx3_model_notes(void) {
  return "experimental: MesenCE-based, not verified against hardware or bsnes/fpga. FX3 has no bsnes or fpga model: it is native under the mesence model (the official spec names "
         "MesenCE as the emulation reference); under bsnes or fpga it is refused unless SNESRECOMP_FX3_ANY_MODEL=1 (an experimental mix with no referee), and then uses the one MesenCE-sourced table. Subclass of the Super FX (\"gsu\"): overrides listed by fx3_overrides(). Clock ratio 1:4 (unit = 1/4 master clock).";
}

int fx3_shapes_register(void) {
  int bad = 0;
  const QmShapeTable *d = fx3_shape_descriptor();
  /* One MesenCE-sourced table under every model (bsnes and fpga share it with mesence); which models may use it is the support row (user, 2026-12-08): native
   * mesence, opt-in bsnes and fpga through SNESRECOMP_FX3_ANY_MODEL. */
  for (int r = 0; r < SHAPE_MODEL_COUNT; r++) {
    DeviceShapeSet *s = device_shape_set("fx3", (ShapeRef)r);
    if (!s) { bad = -1; continue; }
    s->ratio = fx3_shape_ratio;
    bad |= device_shape_mark("fx3", (ShapeRef)r, DSS_F_EXPERIMENTAL, "mesence", "gsu");
    bad |= device_shape_register("fx3", (ShapeRef)r, d);
    bad |= device_shape_register("fx3", (ShapeRef)r, fx3_event_shapes(r == (int)SHAPE_REF_FPGA ? DEV_REF_FPGA : DEV_REF_BSNES));
  }
  bad |= device_shape_support("fx3", "FX3", DSUP_MODEL(SHAPE_REF_MESENCE), DSUP_MODEL(SHAPE_REF_BSNES) | DSUP_MODEL(SHAPE_REF_FPGA), "SNESRECOMP_FX3_ANY_MODEL");
  return bad;
}
