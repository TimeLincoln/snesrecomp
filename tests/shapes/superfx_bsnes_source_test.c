/*
 * superfx_bsnes_source: the bsnes-model Super FX tables (instruction table, device table) against the bsnes Super FX source.
 *
 * The model below is written from the BEHAVIOR of bsnes's GSU (sfc/coprocessor/superfx/{memory,timing,core,superfx,io}.cpp and
 * processor/gsu/instructions.cpp (line numbers below are of those files in ~/Projects/ref/bsnes, 11fa5e7)), not from our core and not from the tables: every instruction is expressed as the sequence of
 * bsnes's own primitives (readOpcode, syncROMBuffer, readROMBuffer, readRAMBuffer, writeRAMBuffer, step, plot flush), with the
 * ROM buffer (romcl) and RAM buffer (ramcl) drained by every step exactly as SuperFX::step does. Nothing is copied.
 *
 * (A) every (key, extras) of the instruction table, for every pair of initial ROM/RAM buffer busy times 0..6 (bsnes's own range),
 *     is evaluated from the table (sfx_shape_eval) and from the model; every STEP's clocks, every Game Pak access in order (an
 *     access the INITIAL buffer state completes inside the instruction is not part of the instruction's shape), the total, and
 *     the buffer state after must be equal.
 * (B) the device table's bsnes entries equal the value of the bsnes rule they stand for (cites below).
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "snes/shapes/superfx_shapes.h"
#include "superfx_dev_timing.h"

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 40) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---- the model ---- */
typedef struct { uint8_t kind; unsigned clocks; uint8_t completion; } MItem;   /* completion: an access a buffer's busy time ends inside a step */
typedef struct { uint8_t bitpend; int same_offset; } MPix;
typedef struct {
  MItem it[640]; unsigned n;
  unsigned romcl, ramcl; int ram_own;       /* ram_own: ramcl was armed by this instruction (its completion access belongs to the shape) */
  unsigned clsr, ms0, md, alt1, alt2;
  unsigned fetch; int line_valid;
  MPix pc[2];
} M;

static unsigned csel(const M *m) { return m->clsr ? 5 : 6; }   /* readOpcode / flush / buffer length: regs.clsr ? 5 : 6 */
static void add(M *m, unsigned kind, unsigned clocks, unsigned completion) { m->it[m->n].kind = (uint8_t)kind; m->it[m->n].clocks = clocks; m->it[m->n].completion = (uint8_t)completion; m->n++; }

/* SuperFX::step (timing.cpp:1-19) */
static void step(M *m, unsigned clocks) {
  add(m, SFX_I_STEP, clocks, 0);
  if (m->romcl) {
    m->romcl -= clocks < m->romcl ? clocks : m->romcl;
    if (m->romcl == 0) add(m, SFX_I_MEM_ROM_READ, 0, 1);
  }
  if (m->ramcl) {
    m->ramcl -= clocks < m->ramcl ? clocks : m->ramcl;
    if (m->ramcl == 0) add(m, SFX_I_MEM_RAM_WRITE, 0, m->ram_own ? 2 : 1);   /* 2: kept; 1: dropped */
  }
}
static void syncROMBuffer(M *m) { if (m->romcl) step(m, m->romcl); }   /* timing.cpp:21-23 */
static void syncRAMBuffer(M *m) { if (m->ramcl) step(m, m->ramcl); }   /* timing.cpp:35-37 */
static void readROMBuffer(M *m) { syncROMBuffer(m); }                  /* timing.cpp:25-28 */
static void readRAMBuffer(M *m) { syncRAMBuffer(m); add(m, SFX_I_MEM_RAM_READ, 0, 0); }   /* timing.cpp:39-42 */
static void writeRAMBuffer(M *m) { syncRAMBuffer(m); m->ramcl = csel(m); m->ram_own = 1; } /* timing.cpp:44-49 */

/* SuperFX::readOpcode (memory.cpp:43-71): one byte of the program stream, source given by the context */
static void readOpcode(M *m) {
  switch (m->fetch) {
  case SFX_FETCH_HIT: step(m, m->clsr ? 1 : 2); break;
  case SFX_FETCH_FILL:
    if (!m->line_valid) { for (unsigned n = 0; n < 16; n++) { step(m, csel(m)); add(m, SFX_I_MEM_ROM_READ, 0, 0); } m->line_valid = 1; }
    else step(m, m->clsr ? 1 : 2);
    break;
  case SFX_FETCH_ROM: syncROMBuffer(m); step(m, csel(m)); add(m, SFX_I_MEM_ROM_READ, 0, 0); break;
  default: syncRAMBuffer(m); step(m, csel(m)); add(m, SFX_I_MEM_RAM_READ, 0, 0); break;
  }
}

/* SuperFX::flushPixelCache (core.cpp:73-103) */
static void flushPixelCache(M *m, MPix *c, unsigned bpp) {
  if (c->bitpend == 0) return;
  for (unsigned n = 0; n < bpp; n++) {
    if (c->bitpend != 0xff) { step(m, csel(m)); add(m, SFX_I_MEM_RAM_READ, 0, 0); }
    step(m, csel(m)); add(m, SFX_I_MEM_RAM_WRITE, 0, 0);
  }
  c->bitpend = 0;
}
/* SuperFX::plot (core.cpp:11-46), transparency/dither/colour never touch the clocks; the pixel is drawn (por.transparent set) */
static void plot(M *m, unsigned bpp, unsigned bit) {
  if (!m->pc[0].same_offset) {
    flushPixelCache(m, &m->pc[1], bpp);
    m->pc[1] = m->pc[0];
    m->pc[0].bitpend = 0; m->pc[0].same_offset = 1;
  }
  m->pc[0].bitpend |= (uint8_t)(1u << bit);
  if (m->pc[0].bitpend == 0xff) { flushPixelCache(m, &m->pc[1], bpp); m->pc[1] = m->pc[0]; m->pc[0].bitpend = 0; }
}
/* SuperFX::rpix (core.cpp:48-71) */
static void rpix(M *m, unsigned bpp) {
  flushPixelCache(m, &m->pc[1], bpp); flushPixelCache(m, &m->pc[0], bpp);
  for (unsigned n = 0; n < bpp; n++) { step(m, csel(m)); add(m, SFX_I_MEM_RAM_READ, 0, 0); }
}

/* does the instruction assign DREG (dr()) or R14 (n == 14)? Then GSU::main updates the ROM buffer after it (superfx.cpp:30-33).
 * instructions.cpp: dr() assignments per opcode; rN assignments with N = opcode & 15. */
static int assigns_dreg(unsigned op, unsigned alt1, unsigned alt2) {
  if (op == 0x03 || op == 0x04) return 1;
  if (op >= 0x40 && op <= 0x4b) return 1;
  if (op == 0x4c) return alt1;
  if (op == 0x4d || op == 0x4f) return 1;
  if (op >= 0x50 && op <= 0x5f) return 1;
  if (op >= 0x60 && op <= 0x6f) return !(alt2 && alt1);   /* CMP (alt3) does not write */
  if (op >= 0x70 && op <= 0x8f) return 1;
  if (op == 0x95 || op == 0x96 || op == 0x97 || op == 0x9e || op == 0x9f) return 1;
  if (op >= 0xc0 && op <= 0xcf) return 1;
  if (op == 0xef) return 1;
  return 0;
}
static int assigns_rn(unsigned op, unsigned alt1, unsigned alt2) {   /* writes r[op & 15] */
  if (op >= 0xa0 && op <= 0xaf) return alt1 || !alt2;              /* LMS, IBT write rN; SMS does not */
  if (op >= 0xf0) return alt1 || !alt2;                            /* LM, IWT write rN; SM does not */
  if ((op >= 0xd0 && op <= 0xde) || (op >= 0xe0 && op <= 0xee)) return 1;   /* INC, DEC */
  return 0;
}

/* One instruction of GSU::main (superfx.cpp:25-40): peekpipe (readOpcode of the next byte), the instruction, the ROM-buffer update. */
static void model_run(M *m, unsigned op, unsigned d14, unsigned bpp) {
  const unsigned alt1 = m->alt1, alt2 = m->alt2;
  readOpcode(m);                                         /* peekpipe: memory.cpp:73-78 */
  if (op >= 0x05 && op <= 0x0f) readOpcode(m);           /* instructionBranch: pipe() */
  else if (op >= 0x30 && op <= 0x3b) { writeRAMBuffer(m); if (!alt1) writeRAMBuffer(m); }   /* instructionStore */
  else if (op >= 0x40 && op <= 0x4b) { readRAMBuffer(m); if (!alt1) readRAMBuffer(m); }     /* instructionLoad */
  else if (op == 0x4c) { if (!alt1) plot(m, bpp, 0); else rpix(m, bpp); }
  else if (op >= 0x80 && op <= 0x8f) { if (!m->ms0) step(m, m->clsr ? 1 : 2); }             /* MULT/UMULT: after reset(), instructions.cpp:228 */
  else if (op == 0x90) { writeRAMBuffer(m); writeRAMBuffer(m); }                              /* SBK */
  else if (op == 0x9f) step(m, (m->ms0 ? 3 : 7) * (m->clsr ? 1 : 2));                        /* FMULT/LMULT: instructions.cpp:304 */
  else if (op >= 0xa0 && op <= 0xaf) {
    if (alt1) { readOpcode(m); readRAMBuffer(m); readRAMBuffer(m); }                          /* LMS */
    else if (alt2) { readOpcode(m); writeRAMBuffer(m); writeRAMBuffer(m); }                   /* SMS */
    else readOpcode(m);                                                                       /* IBT */
  }
  else if (op == 0xdf) { if (!alt2) readROMBuffer(m); else if (!alt1) syncRAMBuffer(m); else syncROMBuffer(m); }   /* GETC / RAMB / ROMB */
  else if (op == 0xef) readROMBuffer(m);                                                      /* GETB, GETBH, GETBL, GETBS */
  else if (op >= 0xf0) {
    readOpcode(m); readOpcode(m);                                                             /* two operand bytes */
    if (alt1) { readRAMBuffer(m); readRAMBuffer(m); }                                         /* LM */
    else if (alt2) { writeRAMBuffer(m); writeRAMBuffer(m); }                                  /* SM */
  }
  /* everything else (STOP, NOP, CACHE, ALU, TO/FROM/WITH, LOOP, ALT, LINK, JMP/LJMP, ...): the fetch only */
  if ((d14 && assigns_dreg(op, alt1, alt2)) || (assigns_rn(op, alt1, alt2) && (op & 15) == 14))
    m->romcl = csel(m);                                                                       /* updateROMBuffer: timing.cpp:30-33 */
}

static void model_init(M *m, uint32_t key, unsigned extras, unsigned rr, unsigned ar, unsigned *bpp) {
  memset(m, 0, sizeof *m);
  m->alt1 = (key >> 8) & 1; m->alt2 = (key >> 9) & 1; m->clsr = (key >> 10) & 1; m->ms0 = (key >> 11) & 1; m->md = (key >> 12) & 3;
  *bpp = (unsigned[]){ 2, 4, 4, 8 }[m->md];
  m->fetch = extras & 3;
  const unsigned pix = (extras >> 2) & 3;
  m->romcl = rr; m->ramcl = ar; m->ram_own = 0;
  /* pixel caches of the context: [0] holds the pixel's own character unless the context moves it (then a flush of [1] happens) */
  m->pc[0].same_offset = 1; m->pc[1].same_offset = 0;
  if (pix == SFX_PIX_FLUSH_FULL) { m->pc[0].same_offset = 0; m->pc[0].bitpend = 0x01; m->pc[1].bitpend = 0xff; }
  if (pix == SFX_PIX_FLUSH_PARTIAL) { m->pc[0].same_offset = 0; m->pc[0].bitpend = 0x01; m->pc[1].bitpend = 0x0f; }
  if (pix == SFX_PIX_FILLS) { m->pc[0].bitpend = 0xfe; m->pc[1].bitpend = 0x3c; }   /* the plotted pixel is bit 0: it completes the cache */
}

static void check_instruction_table(void) {
  const SfxShapeTable *t = sfx_shape_table(SNES_TIMING_REF_BSNES);
  CHECK(t != NULL, "bsnes table built");
  if (!t) return;
  unsigned shown = 0, bad_entries = 0;
  for (uint32_t key = 0; key < SFX_KEYS; key++) {
    const unsigned op = key & 255;
    for (unsigned x = 0; x < SFX_EXTRAS; x++) {
      const SfxShape *s = sfx_shape_lookup(t, key, x);
      const unsigned d14 = (x >> 4) & 1;
      int entry_bad = 0;
      for (unsigned rr = 0; rr <= 6 && !entry_bad; rr++) for (unsigned ar = 0; ar <= 6; ar++) {
        M m; unsigned bpp;
        model_init(&m, key, x, rr, ar, &bpp);
        model_run(&m, op, d14, bpp);
        MItem want[640]; unsigned wn = 0, wtotal = 0;
        for (unsigned i = 0; i < m.n; i++) {
          if (m.it[i].completion == 1) continue;                  /* completed by the initial buffer state: not the instruction's */
          want[wn++] = m.it[i];
          if (m.it[i].kind == SFX_I_STEP) wtotal += m.it[i].clocks;
        }
        SfxItem got[640]; unsigned total = 0, ra = 0, aa = 0;
        const unsigned gn = sfx_shape_eval(t, s, rr, ar, got, 640, &total, &ra, &aa);
        int same = gn == wn && total == wtotal && ra == m.romcl && aa == m.ramcl;
        for (unsigned i = 0; same && i < gn; i++) same = got[i].kind == want[i].kind && (got[i].kind != SFX_I_STEP || got[i].clocks == want[i].clocks);
        g_checks++;
        if (!same) {
          g_fail++; entry_bad = 1; bad_entries++;
          if (shown++ < 14) {
            printf("  key %05X (op %02X alt %u clsr %u ms0 %u md %u) extras %02X rom_rem %u ram_rem %u:\n    table: total %u after %u/%u items", key, op, (key >> 8) & 3, (key >> 10) & 1, (key >> 11) & 1, key >> 12, x, rr, ar, total, ra, aa);
            for (unsigned i = 0; i < gn && i < 40; i++) printf(" %c%u", "SRrwRr"[got[i].kind], got[i].clocks);
            printf("\n    bsnes: total %u after %u/%u items", wtotal, m.romcl, m.ramcl);
            for (unsigned i = 0; i < wn && i < 40; i++) printf(" %c%u", "SRrwRr"[want[i].kind], want[i].clocks);
            printf("\n");
          }
          break;
        }
      }
    }
  }
  printf("instruction table vs bsnes model: %u entries differ at some buffer state (of %u)\n", bad_entries, SFX_KEYS * SFX_EXTRAS);
}

/* ---- (B) device table ---- */
typedef struct { unsigned id; unsigned want; const char *cite; } DevWant;
static void check_device_table(void) {
  /* [c0, c1] values; clsr ? x1 : x0 */
  static const DevWant w[] = {
    { SFX_E_START_DELAY_C0, 0, "io.cpp:70 R15 high byte write sets sfr.g at once; superfx.cpp:26-28 main() then runs the next instruction (idle quantum: step(6) per main() while G is clear)" },
    { SFX_E_START_DELAY_C1, 0, "same" },
    { SFX_E_ACCESS_C0, 6, "memory.cpp:63,68 step(regs.clsr ? 5 : 6)" },
    { SFX_E_ACCESS_C1, 5, "same" },
    { SFX_E_CACHE_HIT_C0, 2, "memory.cpp:55 step(regs.clsr ? 1 : 2)" },
    { SFX_E_CACHE_HIT_C1, 1, "same" },
    { SFX_E_CACHE_FILL_C0, 96, "memory.cpp:49-53 16 x step(regs.clsr ? 5 : 6), no hit step after" },
    { SFX_E_CACHE_FILL_C1, 80, "same" },
    { SFX_E_CACHE_FILL_OVERHEAD_C0, 0, "memory.cpp:49-57 (nothing after the last byte)" },
    { SFX_E_CACHE_FILL_OVERHEAD_C1, 0, "same" },
    { SFX_E_ROMBUF_LATENCY_C0, 6, "timing.cpp:32 romcl = regs.clsr ? 5 : 6" },
    { SFX_E_ROMBUF_LATENCY_C1, 5, "same" },
    { SFX_E_ROMBUF_CPU_R14, 1, "io.cpp:68 if(n == 14) updateROMBuffer()" },
    { SFX_E_ROM_FETCH_OVERLAP, 0, "memory.cpp:62-63 syncROMBuffer then the normal step" },
    { SFX_E_RAM_LOAD_WORD_C0, 0, "timing.cpp:39-42 readRAMBuffer: sync, read, no step" },
    { SFX_E_RAM_LOAD_WORD_C1, 0, "same" },
    { SFX_E_RAM_LOAD_BYTE_C0, 0, "same" },
    { SFX_E_RAM_LOAD_BYTE_C1, 0, "same" },
    { SFX_E_RAM_STORE_STALL_C0, 0, "timing.cpp:44-49 writeRAMBuffer: sync, arm, no step" },
    { SFX_E_RAM_STORE_STALL_C1, 0, "same" },
    { SFX_E_RAM_STORE_BUSY_C0, 6, "timing.cpp:46 ramcl = regs.clsr ? 5 : 6" },
    { SFX_E_RAM_STORE_BUSY_C1, 5, "same" },
    { SFX_E_PLOT_PLANE_C0, 6, "core.cpp:94,98 step(regs.clsr ? 5 : 6) per plane access (read of a partial byte, then the write)" },
    { SFX_E_PLOT_PLANE_C1, 5, "same" },
    { SFX_E_PLOT_BACKGROUND, 0, "core.cpp:94-99 the flush steps synchronously (no background unit)" },
    { SFX_E_RPIX_EXTRA_C0, 0, "core.cpp:64-70 per plane step then read, nothing after" },
    { SFX_E_RPIX_EXTRA_C1, 0, "same" },
    { SFX_E_STOP_IRQ, 0, "instructions.cpp:3-7 stop() (cpu.irq(1)) and sfr.g = 0 inside the STOP instruction, no step after the fetch" },
  };
  const DevTable *d = sfx_event_table(DEV_REF_BSNES);
  CHECK(d->count == SFX_E_COUNT, "device table has %u entries", (unsigned)d->count);
  for (unsigned i = 0; i < sizeof w / sizeof w[0]; i++) {
    const unsigned got = d->e[w[i].id].length;
    CHECK(got == w[i].want, "device entry %s = %u, bsnes rule gives %u (%s)", d->e[w[i].id].name, got, w[i].want, w[i].cite);
    /* the entry's provenance is the bsnes rule (spec 1.3a), not our core: the source string leads with it (and names the file) */
    const char *src = d->e[w[i].id].source;
    CHECK(src && !strncmp(src, "bsnes: ", 7) && strstr(src, ".cpp:"), "device entry %s source names the bsnes rule: \"%s\"", d->e[w[i].id].name, src ? src : "(null)");
  }
}

/* ---- (C) S-CPU-visible and memory behavior of the core against bsnes: the departures found, pinned ----
 * These are BEHAVIOR (spec 6.2a) departures of superfx.c, not of a table; the core is a leaf (spec 9.2) and is not changed here. Each case
 * states the value bsnes produces (cite) and the value our core produces today; the test requires today's value, so a core fix (after
 * approval) changes the pin knowingly. */
#include "superfx.h"
static uint8_t g_rom[1 << 17], g_ram[1 << 16];
static SuperFx *mk_core(void) {
  ChipRefEnv env; chip_ref_env_push(SNES_TIMING_REF_BSNES, &env);
  memset(g_rom, 0x01, sizeof g_rom); memset(g_ram, 0, sizeof g_ram);
  SuperFx *f = superfx_create(g_rom, sizeof g_rom, g_ram, sizeof g_ram);
  chip_ref_env_pop(&env);
  return f;
}
static void start(SuperFx *f, unsigned pbr, unsigned scmr) {
  superfx_cpu_write_io(f, 0x3039, 0); superfx_cpu_write_io(f, 0x3037, 0); superfx_cpu_write_io(f, 0x303a, (uint8_t)scmr);
  superfx_cpu_write_io(f, 0x3038, 0); superfx_cpu_write_io(f, 0x3034, (uint8_t)pbr);
  superfx_cpu_write_io(f, 0x301e, 0); superfx_cpu_write_io(f, 0x301f, 0);
}
static void departs(const char *id, unsigned bsnes, unsigned ours, unsigned pinned_ours, const char *cite) {
  CHECK(ours == pinned_ours, "%s: our core now gives %u (pinned %u): the pin must be updated knowingly", id, ours, pinned_ours);
  printf("%s %s: bsnes %u, ours %u (%s)\n", bsnes == ours ? "agree  " : "DEPARTS", id, bsnes, ours, cite);
}
static void agrees(const char *id, unsigned bsnes, unsigned ours, const char *cite) {
  CHECK(ours == bsnes, "%s: bsnes %u, ours %u (%s)", id, bsnes, ours, cite);
  printf("%s %s: bsnes %u, ours %u (%s)\n", bsnes == ours ? "agree  " : "DEPARTS", id, bsnes, ours, cite);
}
static void check_core_behavior(void) {
  SuperFx *f;
  /* C1: $3030/$3031 read the SFR through its mask 0x9f7e (registers.hpp SFR::operator uint), so bits 0, 7 (low) and 13, 14 (high) read 0 */
  f = mk_core();
  superfx_cpu_write_io(f, 0x3030, 0x81);
  agrees("C1 SFR low byte reserved bits 0,7 read back", 0x00, superfx_cpu_read_io(f, 0x3030), "io.cpp:15 `return regs.sfr >> 0`, registers.hpp SFR::operator uint = data & 0x9f7e");
  superfx_cpu_write_io(f, 0x3031, 0x60);
  agrees("C1 SFR high byte bits 13,14 read back", 0x00, superfx_cpu_read_io(f, 0x3031), "io.cpp:19 `regs.sfr >> 8`, same mask");
  superfx_destroy(f);
  /* C2: GSU program in the RAM banks $60-$7F: bsnes maps all of them to RAM, mirrored by the RAM size (memory.cpp:20-27, :65-69) */
  {
    static const unsigned pbrs[] = { 0x60, 0x6f, 0x70, 0x71, 0x72, 0x7f };
    for (unsigned i = 0; i < sizeof pbrs / sizeof pbrs[0]; i++) {
      f = mk_core();
      g_ram[0] = 0xA1; g_ram[1] = 5; g_ram[2] = 0x00;                   /* IBT R1,#5 ; STOP (the 64 KiB RAM mirrors in every bank) */
      start(f, pbrs[i], 0x18);
      superfx_sync(f, 4000);
      char id[64]; snprintf(id, sizeof id, "C2 program at pbr $%02x (RAM) runs", pbrs[i]);
      agrees(id, 5, superfx_cpu_read_io(f, 0x3002), "memory.cpp:20-27 read $60-$7f:0000-ffff -> ram.read(addr & ramMask); :65-69 readOpcode");
      superfx_destroy(f);
    }
  }
  /* C2b: the RAM size mirrors (ramMask = size - 1): an 8 KiB RAM, program fetched from $65:2000 = RAM offset 0 */
  {
    ChipRefEnv env; chip_ref_env_push(SNES_TIMING_REF_BSNES, &env);
    memset(g_rom, 0x01, sizeof g_rom); memset(g_ram, 0, sizeof g_ram);
    f = superfx_create(g_rom, sizeof g_rom, g_ram, 0x2000);
    chip_ref_env_pop(&env);
    g_ram[0] = 0xA1; g_ram[1] = 9; g_ram[2] = 0x00;
    superfx_cpu_write_io(f, 0x3039, 0); superfx_cpu_write_io(f, 0x3037, 0); superfx_cpu_write_io(f, 0x303a, 0x18);
    superfx_cpu_write_io(f, 0x3038, 0); superfx_cpu_write_io(f, 0x3034, 0x65);
    superfx_cpu_write_io(f, 0x301e, 0x00); superfx_cpu_write_io(f, 0x301f, 0x20);
    superfx_sync(f, 4000);
    agrees("C2b 8 KiB RAM mirrored: program at $65:2000 runs", 9, superfx_cpu_read_io(f, 0x3002), "memory.cpp:26 ram.read(addr & ramMask), ramMask = size - 1");
    superfx_destroy(f);
  }
  /* C3: the GSU waits while SCMR.RON is clear (it cannot read the ROM): bsnes steps 6 and retries until the S-CPU sets RON */
  f = mk_core();
  g_rom[0] = 0xA1; g_rom[1] = 7; g_rom[2] = 0x00;                     /* IBT R1,#7 ; STOP */
  start(f, 0, 0x00);
  superfx_sync(f, 4000);
  departs("C3 RON clear: GSU still running (G)", 1, (superfx_cpu_read_io(f, 0x3030) >> 5) & 1, 0, "memory.cpp:3-8 `while(!regs.scmr.ron) { step(6); synchronizeCPU(); ... }`");
  departs("C3 RON clear: R1 written", 0, superfx_cpu_read_io(f, 0x3002), 7, "same");
  superfx_destroy(f);
  /* C4: the S-CPU sees the GSU at step granularity in bsnes (SuperFX::step calls synchronizeCPU after every step); ours runs whole
   * instructions, each only when 6 clocks of credit are due. STOP as the first program byte: the NOP of the start fills the line (96), STOP
   * then fetches from the cache (2) and clears G at clock 98 (idle phase 0); a read at clock 100 sees it in bsnes, ours only from 102. */
  f = mk_core();
  g_rom[0] = 0x00;
  start(f, 0, 0x18);
  superfx_sync(f, 100);
  departs("C4 G at clock 100 of a 98-clock STOP", 0, (superfx_cpu_read_io(f, 0x3030) >> 5) & 1, 1, "superfx.cpp:14-16 synchronizeCPU, timing.cpp:17-18 after every step; instructions.cpp:2-9");
  superfx_sync(f, 102);
  departs("C4 G at clock 102", 0, (superfx_cpu_read_io(f, 0x3030) >> 5) & 1, 0, "same");
  superfx_destroy(f);
}

/* ---- (D) bsnes rules the table's key space cannot express (GAP: reported, not fixed; the format, not a value, is missing) ---- */
static void report_gaps(void) {
  const SfxShapeTable *t = sfx_shape_table(SNES_TIMING_REF_BSNES);
  /* G1: the WITH flag B is not in the key. MOVE Rn,Rs (opcode $1N with B set) assigns Rn (instructions.cpp:63-70), so MOVE R14,Rs arms the ROM
   * buffer after the instruction (superfx.cpp:30-33); MOVES (FROM with B set) assigns DREG (instructions.cpp:327-337). The table's $1E is the
   * TO form (B clear), which assigns nothing. */
  for (unsigned c = 0; c < 2; c++) {
    const SfxShape *to14 = sfx_shape_lookup(t, sfx_key(0x1e, 0, c, 0, 0), sfx_extras(SFX_FETCH_HIT, 0, 0));
    const unsigned want = c ? 5 : 6;
    printf("GAP G1 WITH flag B not keyed: MOVE R14,Rs (clsr %u): bsnes arms the ROM buffer (%u clocks); the table's $1E (TO, B clear) leaves %u\n", c, want, to14->rom_after);
    CHECK(to14->rom_after == 0, "G1 pin: the table's $1E leaves no ROM buffer (a key with B would change this knowingly)");
  }
  printf("GAP G2 an operand fetch that crosses a 16-byte cache line is a second line fill (memory.cpp:46-53); the key has one fetch source per instruction\n");
  printf("GAP G3 an instruction whose opcode is the last cached byte (offset 511) and whose operands are fetched uncached (memory.cpp:44-45, 60-70) mixes sources; one source per instruction here\n");
  printf("GAP G4 a line fill with PBR >= $60 reads RAM (memory.cpp:51 read(sp++) -> :20-27); the fill context is ROM only (steps are equal, the access kind differs)\n");
  printf("GAP G5 an S-CPU write of R14 leaves R14.modified set (io.cpp:64-68), so the first instruction after it re-arms the ROM buffer (superfx.cpp:30-33); no extras bit says so\n");
  printf("GAP G6 RON/RAN clear: the GSU waits in read()/write() until the S-CPU sets them (memory.cpp:3-8, 12-17, 21-26, 34-39): a wait for an S-CPU write, not a length\n");
  printf("GAP G7 edges: bsnes lets the S-CPU run after every SuperFX::step (timing.cpp:17-18), i.e. at every STEP item boundary; the table's only edge is the instruction end (the core runs whole instructions)\n");
}

int main(void) {
  check_device_table();
  check_instruction_table();
  check_core_behavior();
  report_gaps();
  printf("superfx bsnes source: %u checks, %u failures\n", g_checks, g_fail);
  return g_fail != 0;
}
