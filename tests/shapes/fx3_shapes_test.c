/*
 * fx3_shapes: the FX3 instruction table (MesenCE rules, ratio 1:4) equals an independent computation.
 *
 * The independent computation below is a direct transcription of MesenCE's timing accounting as a live simulation: Step() with the ROM-buffer and
 * RAM-write delay counters (Gsu.h:72-92), ReadProgramByte / InitProgramCache (Gsu.cpp:311-370), WaitRomOperation / WaitRamOperation
 * (Gsu.cpp:409-423), ReadRamBuffer / WriteRam / ReadRomBuffer (Gsu.cpp:454-474), WriteRegister (Gsu.cpp:382-392), and each opcode's body in the
 * order MesenCE's Exec() dispatches it (Gsu.cpp:145-269, Gsu.Instructions.cpp). The table is built from per-opcode item lists; this model runs the
 * opcode. They share no code. For every (key, extras) and several initial buffer states the items must be equal: every STEP, every Game Pak
 * access in order, the totals and the buffer state afterwards.
 * Also: the anchors computed by hand from the cited lines, lookup coverage, the hash pin, the 1:4 ratio, the registry entry (device "fx3", parent
 * "gsu", source "mesence", experimental flag, one source for both references) and the override list.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/fx3_shapes.h"
#include "snes/shapes/device_shapes.h"

#define GOLDEN_HASH 0xf094cab98823cdc0ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---------------- the independent model: MesenCE's accounting, executed ---------------- */
typedef struct { uint8_t valid, x, y; } PCache;      /* GsuPixelCache: X (x & 0xF8), Y, ValidBits */
typedef struct {
  unsigned clsr, hs, md, alt1, alt2, prefix, dest, bank, pbr, bpp;
  unsigned r15, cachebase; int cache_valid[32];
  unsigned romdelay, ramdelay;
  PCache prim, sec; unsigned px, py;
  SfxItem log[512]; unsigned n;
} M;
static void lg(M *m, unsigned kind, unsigned c) { m->log[m->n++] = (SfxItem){ (uint8_t)kind, (uint8_t)c, 0, 0, 0 }; }
static void m_step(M *m, unsigned cycles) {            /* Gsu.h:72 Step() */
  lg(m, SFX_I_STEP, cycles);
  if (m->romdelay) { m->romdelay -= cycles < m->romdelay ? cycles : m->romdelay; if (!m->romdelay) lg(m, SFX_I_MEM_ROM_READ, 0); }
  if (m->ramdelay) { m->ramdelay -= cycles < m->ramdelay ? cycles : m->ramdelay; if (!m->ramdelay) lg(m, SFX_I_MEM_RAM_WRITE, 0); }
}
static unsigned c5or6(M *m) { return m->clsr ? 5 : 6; }
static void wait_rom(M *m) { if (m->romdelay) m_step(m, m->romdelay); }
static void wait_ram(M *m) { if (m->ramdelay) m_step(m, m->ramdelay); }
static void init_cache(M *m, unsigned cache_addr) {     /* Gsu.cpp:311 */
  if (m->pbr <= 0x6F) wait_rom(m); else wait_ram(m);
  for (int i = 0; i < 16; i++) lg(m, m->pbr <= 0x6F ? SFX_I_MEM_ROM_READ : SFX_I_MEM_RAM_READ, 0);
  m_step(m, m->clsr ? 5 * 16 : 6 * 16);
  m->cache_valid[cache_addr >> 4] = 1;
}
static void read_prog(M *m) {                           /* Gsu.cpp:347 */
  unsigned ca = (m->r15 - m->cachebase) & 0xFFFF;
  if (ca < 512) {
    if (!m->cache_valid[ca >> 4]) init_cache(m, ca & 0xFFF0);
    m_step(m, m->clsr ? 1 : 2);
  } else {
    if (m->pbr <= 0x6F) wait_rom(m); else wait_ram(m);
    m_step(m, c5or6(m));
    lg(m, m->pbr <= 0x6F ? SFX_I_MEM_ROM_READ : SFX_I_MEM_RAM_READ, 0);
  }
}
static void read_operand(M *m) { m->r15++; read_prog(m); }   /* Gsu.cpp:332: R15++ then the next byte */
static void write_register(M *m, unsigned reg) { if (reg == 14) m->romdelay = c5or6(m); }   /* Gsu.cpp:382 */
static void write_dest(M *m) { write_register(m, m->dest); }
static void read_ram_buffer(M *m) { wait_ram(m); lg(m, SFX_I_MEM_RAM_READ, 0); }   /* Gsu.cpp:460 */
static void write_ram(M *m) { wait_ram(m); m->ramdelay = c5or6(m); }              /* Gsu.cpp:467 */
static void read_rom_buffer(M *m) { wait_rom(m); }
static void write_pixel_cache(M *m, PCache *c) {        /* Gsu.Instructions.cpp:702 */
  if (!c->valid) return;
  for (unsigned i = 0; i < m->bpp; i++) {
    if (c->valid != 0xFF) { m_step(m, c5or6(m)); lg(m, SFX_I_MEM_RAM_READ, 0); }
    m_step(m, c5or6(m));
    lg(m, SFX_I_MEM_RAM_WRITE, 0);
  }
  c->valid = 0;
}
static void flush_primary(M *m, unsigned x, unsigned y) { write_pixel_cache(m, &m->sec); m->sec = m->prim; m->prim.valid = 0; m->prim.x = x & 0xF8; m->prim.y = y; }
static void draw_pixel(M *m, unsigned x, unsigned y) {  /* Gsu.Instructions.cpp:667 (a drawn, not transparent, pixel) */
  if (m->prim.x != (x & 0xF8) || m->prim.y != y) flush_primary(m, x, y);
  m->prim.valid |= 1u << ((x & 7) ^ 7);
  if (m->prim.valid == 0xFF) flush_primary(m, x, y);
}
static void read_pixel(M *m) {                          /* Gsu.Instructions.cpp:635 */
  write_pixel_cache(m, &m->sec); write_pixel_cache(m, &m->prim);
  for (unsigned i = 0; i < m->bpp; i++) { lg(m, SFX_I_MEM_RAM_READ, 0); m_step(m, c5or6(m)); }
}

/* One instruction, in the order Exec() dispatches it (Gsu.cpp:140-281). */
static void m_exec(M *m, unsigned op) {
  read_prog(m);   /* ReadOpCode: the next byte is fetched at the start of every instruction */
  const unsigned n = op & 15;
  if (op == 0x00 || op == 0x01 || op == 0x02) return;                        /* STOP (Gsu.Instructions.cpp:5), NOP, CACHE: no step */
  if (op >= 0x05 && op <= 0x0F) { read_operand(m); return; }                  /* Branch: one operand byte */
  if (op == 0x03 || op == 0x04) { write_dest(m); return; }                    /* LSR, ROL */
  if (op >= 0x10 && op <= 0x1F) { if (m->prefix) write_register(m, n); return; }   /* TO / MOVE */
  if (op >= 0x20 && op <= 0x2F) return;                                       /* WITH */
  if (op >= 0x30 && op <= 0x3B) { write_ram(m); if (!m->alt1) write_ram(m); return; }   /* STORE */
  if (op >= 0x3C && op <= 0x3F) return;                                       /* LOOP, ALT1-3 */
  if (op >= 0x40 && op <= 0x4B) { read_ram_buffer(m); if (!m->alt1) read_ram_buffer(m); write_dest(m); return; }   /* LOAD */
  if (op == 0x4C) { if (m->alt1) { read_pixel(m); write_dest(m); } else draw_pixel(m, m->px, m->py); return; }   /* RPIX / PLOT */
  if (op == 0x4D || op == 0x4F) { write_dest(m); return; }                    /* SWAP, NOT */
  if (op == 0x4E) return;                                                     /* COLOR / CMODE */
  if (op >= 0x50 && op <= 0x5F) { write_dest(m); return; }                    /* ADD, ADC */
  if (op >= 0x60 && op <= 0x6F) { if (!m->alt2 || !m->alt1) write_dest(m); return; }   /* SUB, SBC, CMP (no write) */
  if (op == 0x70) return;                                                     /* MERGE under FX3: ProcessCommandFx3, no step (Gsu.Instructions.cpp:215) */
  if (op >= 0x71 && op <= 0x7F) { write_dest(m); return; }                    /* AND, BIC */
  if (op >= 0x80 && op <= 0x8F) { write_dest(m); m_step(m, m->hs ? 1 : 2); return; }   /* MULT: Gsu.Instructions.cpp:307 */
  if (op == 0x90) { write_ram(m); write_ram(m); return; }                     /* SBK */
  if (op >= 0x91 && op <= 0x94) return;                                       /* LINK */
  if (op >= 0x95 && op <= 0x97) { write_dest(m); return; }                    /* SEX, ASR, ROR */
  if (op >= 0x98 && op <= 0x9D) return;                                       /* JMP, LJMP */
  if (op == 0x9E) { write_dest(m); return; }                                  /* LOB */
  if (op == 0x9F) { write_dest(m); m_step(m, (m->hs ? 3 : 7) * (m->clsr ? 1 : 2)); return; }   /* FMULT, LMULT: :327 */
  if (op >= 0xA0 && op <= 0xAF) {                                             /* IBT, LMS, SMS */
    if (m->alt1) { read_operand(m); read_ram_buffer(m); read_ram_buffer(m); write_register(m, n); }
    else if (m->alt2) { read_operand(m); write_ram(m); write_ram(m); }
    else { read_operand(m); write_register(m, n); }
    return;
  }
  if (op >= 0xB0 && op <= 0xBF) { if (m->prefix) write_dest(m); return; }     /* FROM / MOVES */
  if (op == 0xC0 || (op >= 0xC1 && op <= 0xCF)) { write_dest(m); return; }    /* HIB, OR, XOR */
  if (op >= 0xD0 && op <= 0xDE) { write_register(m, n); return; }             /* INC */
  if (op == 0xDF) { if (!m->alt2) read_rom_buffer(m); else if (!m->alt1) wait_ram(m); else wait_rom(m); return; }   /* GETC, RAMB, ROMB */
  if (op >= 0xE0 && op <= 0xEE) { write_register(m, n); return; }             /* DEC */
  if (op == 0xEF) { read_rom_buffer(m); write_dest(m); return; }              /* GETB* */
  /* 0xF0-0xFF: IWT, LM, SM */
  if (m->alt1) { read_operand(m); read_operand(m); read_ram_buffer(m); read_ram_buffer(m); write_register(m, n); }
  else if (m->alt2) { read_operand(m); read_operand(m); write_ram(m); write_ram(m); }
  else { read_operand(m); read_operand(m); write_register(m, n); }
}

static void setup(M *m, uint32_t key, unsigned x, unsigned rom_rem, unsigned ram_rem, unsigned var) {
  memset(m, 0, sizeof *m);
  const unsigned alt = (key >> 8) & 3, fetch = x & 3, pix = (x >> 2) & 3, d14 = (x >> 4) & 1, b = (x >> 5) & 1;
  m->alt1 = alt & 1; m->alt2 = alt >> 1; m->clsr = (key >> 10) & 1; m->hs = (key >> 11) & 1; m->md = key >> 12;
  static const uint8_t bpp[4] = { 2, 4, 4, 8 };       /* Gsu.cpp:598-605 */
  m->bpp = bpp[m->md]; m->prefix = b; m->dest = d14 ? 14 : 3 + var % 9; m->bank = 0;
  m->cachebase = 0x1000; m->romdelay = rom_rem; m->ramdelay = ram_rem;
  const unsigned line = 0x20 + (var % 0x18) * 16, in = var % 9;
  if (fetch == SFX_FETCH_HIT || fetch == SFX_FETCH_FILL) {
    m->pbr = var & 1 ? 0x6F : 0x2C; m->r15 = 0x1000 + line + in;
    for (int i = 0; i < 32; i++) m->cache_valid[i] = fetch == SFX_FETCH_HIT;
  } else if (fetch == SFX_FETCH_ROM) { m->pbr = 0x40 + var % 0x30; m->r15 = 0x4000 + line + in; }   /* up to $6F: the FX3 ROM range */
  else { m->pbr = 0x70 + var % 0x10; m->r15 = 0x4000 + line + in; }
  m->px = 0x13; m->py = 0x24;
  const unsigned bit = 1u << ((m->px & 7) ^ 7);
  if (pix == SFX_PIX_NONE) { m->prim = (PCache){ 0, 0x10, 0x24 }; m->sec = (PCache){ 0, 0, 0 }; }
  if (pix == SFX_PIX_FLUSH_FULL) { m->prim = (PCache){ 1, 0x18, 0x24 }; m->sec = (PCache){ 0xFF, 0, 0 }; }
  if (pix == SFX_PIX_FLUSH_PARTIAL) { m->prim = (PCache){ 1, 0x18, 0x24 }; m->sec = (PCache){ 0x0F, 0, 0 }; }
  if (pix == SFX_PIX_FILLS) { m->prim = (PCache){ (uint8_t)(0xFF & ~bit), 0x10, 0x24 }; m->sec = (PCache){ 0x3C, 0, 0 }; }
}

static int same(const SfxItem *a, unsigned na, const SfxItem *b, unsigned nb) {
  if (na != nb) return 0;
  for (unsigned i = 0; i < na; i++) if (a[i].kind != b[i].kind || a[i].clocks != b[i].clocks) return 0;
  return 1;
}

static void check_against_model(const Fx3ShapeTable *t) {
  unsigned mism = 0;
  for (uint32_t key = 0; key < FX3_KEYS; key++)
    for (unsigned x = 0; x < FX3_EXTRAS; x++) {
      const Fx3Shape *s = fx3_shape_lookup(t, key, x);
      if (!s) { CHECK(0, "no shape %05X/%u", key, x); continue; }
      /* idle buffers always; busy buffer pairs on a rotating selection that covers 1..14 for each */
      const unsigned h = key * 31u + x * 7u;
      const unsigned pairs[4][2] = { { 0, 0 }, { 1 + h % 14, 0 }, { 0, 1 + (h / 3) % 14 }, { 1 + (h / 5) % 14, 1 + (h / 7) % 14 } };
      for (unsigned p = 0; p < 4; p++) {
        M m; setup(&m, key, x, pairs[p][0], pairs[p][1], h);
        m_exec(&m, key & 255);
        SfxItem got[600]; unsigned total = 0, ra = 0, aa = 0;
        const unsigned n = fx3_shape_eval(t, s, pairs[p][0], pairs[p][1], got, 600, &total, &ra, &aa);
        unsigned mt = 0; for (unsigned i = 0; i < m.n; i++) if (m.log[i].kind == SFX_I_STEP) mt += m.log[i].clocks;
        const int ok = same(m.log, m.n, got, n) && total == mt && ra == m.romdelay && aa == m.ramdelay;
        if (!ok && ++mism <= 6)
          printf("  mismatch key %05X (op %02X alt %u clsr %u ms0 %u md %u) extras %u rem %u/%u: model %u items total %u after %u/%u; table %u items total %u after %u/%u\n",
                 key, key & 255, (key >> 8) & 3, (key >> 10) & 1, (key >> 11) & 1, key >> 12, x, pairs[p][0], pairs[p][1], m.n, mt, m.romdelay, m.ramdelay, n, total, ra, aa);
        CHECK(ok, "key %05X extras %u pair %u differs from the model", key, x, p);
      }
    }
}

/* ---------------- anchors computed by hand from the cited lines ---------------- */
static unsigned total_of(unsigned op, unsigned alt, unsigned clsr, unsigned ms0, unsigned md, unsigned fetch, unsigned pix, unsigned d14, unsigned b) {
  const Fx3ShapeTable *t = fx3_shape_table();
  const Fx3Shape *s = fx3_shape_lookup(t, sfx_key(op, alt, clsr, ms0, md), fx3_extras(fetch, pix, d14, b));
  SfxItem o[600]; unsigned tot = 0, r = 0, a = 0;
  fx3_shape_eval(t, s, 0, 0, o, 600, &tot, &r, &a);
  return tot;
}
static void check_anchors(void) {
  CHECK(total_of(0x01, 0, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2, "NOP, cache hit, 10.7 MHz: Gsu.cpp:356 -> 2 units");
  CHECK(total_of(0x01, 0, 1, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 1, "NOP, cache hit, 21.4 MHz -> 1 unit");
  CHECK(total_of(0x01, 0, 0, 0, 0, SFX_FETCH_ROM, 0, 0, 0) == 6, "NOP, ROM fetch, 10.7 MHz: Gsu.cpp:367 -> 6");
  CHECK(total_of(0x01, 0, 1, 0, 0, SFX_FETCH_ROM, 0, 0, 0) == 5, "NOP, ROM fetch, 21.4 MHz -> 5");
  CHECK(total_of(0x01, 0, 0, 0, 0, SFX_FETCH_FILL, 0, 0, 0) == 96 + 2, "NOP, line fill, 10.7 MHz: 16 * 6 (Gsu.cpp:327) then the hit step (:356) -> 98");
  CHECK(total_of(0x01, 0, 1, 0, 0, SFX_FETCH_FILL, 0, 0, 0) == 80 + 1, "NOP, line fill, 21.4 MHz -> 81");
  CHECK(total_of(0x70, 0, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2 && total_of(0x70, 3, 1, 1, 3, SFX_FETCH_HIT, 0, 0, 0) == 1, "MERGE (firmware command) costs only its fetch (Gsu.Instructions.cpp:215)");
  CHECK(total_of(0x00, 0, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2, "STOP costs only its fetch");
  CHECK(total_of(0x85, 0, 1, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 1 + 2 && total_of(0x85, 0, 1, 1, 0, SFX_FETCH_HIT, 0, 0, 0) == 1 + 1, "MULT extra: 2 (1 with MS0), not scaled by CLSR (Gsu.Instructions.cpp:307)");
  CHECK(total_of(0x85, 0, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2 + 2, "MULT, 10.7 MHz: fetch 2 + extra 2");
  CHECK(total_of(0x9F, 1, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2 + 7 * 2 && total_of(0x9F, 1, 1, 1, 0, SFX_FETCH_HIT, 0, 0, 0) == 1 + 3, "LMULT: (7, or 3 with MS0) * (1 at 21.4 MHz, else 2) (:327)");
  CHECK(total_of(0xF1, 0, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 6 && total_of(0xF1, 0, 0, 0, 0, SFX_FETCH_ROM, 0, 0, 0) == 18, "IWT: opcode fetch + two operand fetches");
  CHECK(total_of(0x31, 1, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2, "STB issues the RAM write without a step (Gsu.cpp:467-474)");
  CHECK(total_of(0x31, 0, 0, 0, 0, SFX_FETCH_HIT, 0, 0, 0) == 2 + 6, "STW: the second write waits the first one's 6 units (WaitRamOperation, Gsu.cpp:469)");
  CHECK(total_of(0x4C, 0, 0, 0, 0, SFX_FETCH_HIT, SFX_PIX_FLUSH_FULL, 0, 0) == 2 + 2 * 6 && total_of(0x4C, 0, 0, 0, 3, SFX_FETCH_HIT, SFX_PIX_FLUSH_PARTIAL, 0, 0) == 2 + 8 * 2 * 6,
        "PLOT flush: per plane one write step, two when the cache is partial (Gsu.Instructions.cpp:719-727)");
  CHECK(total_of(0x4C, 1, 1, 0, 1, SFX_FETCH_HIT, SFX_PIX_NONE, 0, 0) == 1 + 4 * 5, "RPIX: one step per plane read (:649)");
  /* a pending ROM buffer: GETB waits for it (WaitRomOperation, Gsu.cpp:409) */
  { const Fx3ShapeTable *t = fx3_shape_table(); SfxItem o[64]; unsigned tot, r, a;
    fx3_shape_eval(t, fx3_shape_lookup(t, sfx_key(0xEF, 0, 0, 0, 0), fx3_extras(SFX_FETCH_HIT, 0, 0, 0)), 5, 0, o, 64, &tot, &r, &a);
    CHECK(tot == 5 && r == 0, "GETB: the fetch drains 2 of the 5 units, the wait takes the other 3 (total %u)", tot);
    /* IBT to R14 starts the buffer at the write (Gsu.cpp:388); no later step in the instruction */
    fx3_shape_eval(t, fx3_shape_lookup(t, sfx_key(0xAE, 0, 0, 0, 0), fx3_extras(SFX_FETCH_HIT, 0, 0, 0)), 0, 0, o, 64, &tot, &r, &a);
    CHECK(tot == 4 && r == 6, "IBT R14: 2 fetches, buffer busy 6 afterwards (%u/%u)", tot, r);
    /* MULT to R14: the multiplier's extra step already drains the new buffer */
    fx3_shape_eval(t, fx3_shape_lookup(t, sfx_key(0x85, 0, 0, 0, 0), fx3_extras(SFX_FETCH_HIT, 0, 1, 0)), 0, 0, o, 64, &tot, &r, &a);
    CHECK(tot == 4 && r == 4, "MULT to R14: buffer 6 - 2 extra units = 4 left (%u/%u)", tot, r);
    /* MOVE to R14 (WITH R3; TO R14) is covered through extras bit 5 */
    fx3_shape_eval(t, fx3_shape_lookup(t, sfx_key(0x1E, 0, 1, 0, 0), fx3_extras(SFX_FETCH_HIT, 0, 0, 1)), 0, 0, o, 64, &tot, &r, &a);
    CHECK(tot == 1 && r == 5, "MOVE R14 starts the ROM buffer (%u/%u)", tot, r);
    fx3_shape_eval(t, fx3_shape_lookup(t, sfx_key(0x1E, 0, 1, 0, 0), fx3_extras(SFX_FETCH_HIT, 0, 0, 0)), 0, 0, o, 64, &tot, &r, &a);
    CHECK(tot == 1 && r == 0, "TO R14 (no prefix) does not");
  }
}

int main(void) {
  const Fx3ShapeTable *t = fx3_shape_table();
  CHECK(t != NULL, "table built");
  if (!t) return 1;
  check_against_model(t);
  check_anchors();

  /* lookup coverage and out of range */
  unsigned missing = 0;
  for (uint32_t k = 0; k < FX3_KEYS; k++) for (unsigned x = 0; x < FX3_EXTRAS; x++) missing += fx3_shape_lookup(t, k, x) == NULL;
  CHECK(!missing, "%u missing entries", missing);
  CHECK(fx3_shape_lookup(t, FX3_KEYS, 0) == NULL && fx3_shape_lookup(t, 0, FX3_EXTRAS) == NULL, "out of range lookups are NULL");

  /* the hash pin, and that a mutated step changes it */
  CHECK(t->hash == GOLDEN_HASH, "hash %#llx", (unsigned long long)t->hash);
  CHECK(fx3_shape_table_hash(t) == t->hash, "hash is reproducible");
  { Fx3ShapeTable m = *t; SfxItem *pool = malloc(sizeof(SfxItem) * t->npool); memcpy(pool, t->pool, sizeof(SfxItem) * t->npool); m.pool = pool;
    for (unsigned i = 0; i < m.npool; i++) if (pool[i].kind == SFX_I_STEP) { pool[i].clocks++; break; }
    CHECK(fx3_shape_table_hash(&m) != t->hash, "mutation changes the hash"); free(pool); }

  /* the clock ratio is exactly 1:4 and lengths are exact quarters */
  CHECK(fx3_shape_ratio.master_num == 1 && fx3_shape_ratio.master_den == 4, "ratio 1/4");
  { unsigned q; const uint64_t w = fx3_units_to_master(98, &q); CHECK(w == 24 && q == 2, "98 units = 24 master clocks + 2 quarters"); }
  { const Fx3Shape *s = fx3_shape_lookup(t, sfx_key(0x01, 0, 0, 0, 0), fx3_extras(SFX_FETCH_FILL, 0, 0, 0));
    const QmShapeTable *d = fx3_shape_descriptor();
    CHECK(s->fixed_total == 98 && d->length(d->table, sfx_key(0x01, 0, 0, 0, 0), fx3_extras(SFX_FETCH_FILL, 0, 0, 0)) == 24, "descriptor length is the chip-convention floor (24), the exact value is fixed_total 98 units"); }

  /* descriptor, edges (instruction ends only) */
  const QmShapeTable *d = fx3_shape_descriptor();
  CHECK(d && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "fx3") && d->hash == t->hash && d->table == t && d->count == FX3_KEYS, "descriptor");
  unsigned ne = 0; const QmEdge *e = d->edges(d->table, sfx_key(0x10, 0, 0, 0, 0), 0, &ne);
  CHECK(e && ne >= 1 && e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "edges: the start row");
  /* step edges (spec 5.3), MesenCE: Gsu::Run tests the target between instructions only (Gsu.cpp:131-133), so the rows after each stored STEP are not cuttable
   * (empty mask), and they carry QM_EDGE_RUNTIME (a buffer wait before them moves them). Rebuilt here from the stored items for every entry; the row format
   * is the one of the mesence non-FX3 GSU table, so the two tables' rows do not diverge. The FX3 hash does not include them. */
  { unsigned bad = 0, multi = 0;
    for (uint32_t k = 0; k < FX3_KEYS; k += 3) for (unsigned x = 0; x < FX3_EXTRAS; x++) {
      const Fx3Shape *sh = fx3_shape_lookup(t, k, x); const SfxItem *it = fx3_shape_items(t, sh);
      QmEdge want[64]; unsigned nw = 0, cum = 0;
      want[nw++] = (QmEdge){ 0, QM_ANY_EVENT, 0, QM_EDGE_MEMBER_END };
      for (unsigned i = 0; i < sh->n; i++) if (it[i].kind == SFX_I_STEP) { cum += it[i].clocks; if (cum < sh->fixed_total) want[nw++] = (QmEdge){ cum, 0, 0, QM_EDGE_RUNTIME }; }
      unsigned n2 = 0; const QmEdge *g = d->edges(d->table, k, x, &n2);
      int ok = g && n2 == nw;
      for (unsigned i = 0; ok && i < n2; i++) ok = g[i].offset == want[i].offset && g[i].cut_mask == want[i].cut_mask && g[i].back == want[i].back && g[i].flags == want[i].flags;
      bad += !ok; multi += n2 > 1;
    }
    CHECK(!bad && multi > 1000, "step edges: %u entries differ, %u with several rows", bad, multi); }
  CHECK(d->lookup(d->table, FX3_KEYS, 0) == NULL, "descriptor lookup out of range");

  /* the registry: its own device, a subclass of "gsu", one source for both references, experimental as data */
  device_shape_registry_clear();
  CHECK(fx3_shapes_register() == 0, "register");
  CHECK(fx3_shapes_register() == 0, "register is idempotent");
  for (int r = 0; r < SHAPE_REF_COUNT; r++) {
    const DeviceShapeSet *s = device_shape_set("fx3", (ShapeRef)r);
    CHECK(s && s->ref == (ShapeRef)r && !strcmp(s->device, "fx3"), "fx3 set exists for ref %d", r);
    CHECK(s->tables[QM_SHAPE_INSN] == d, "ref %d: one table for both references", r);
    CHECK(s->ratio.master_num == 1 && s->ratio.master_den == 4, "ref %d: set ratio 1/4", r);
    CHECK(s->parent && !strcmp(s->parent, "gsu"), "ref %d: parent gsu (spec 3.6 subclass)", r);
    CHECK(s->source && !strcmp(s->source, "mesence"), "ref %d: source mesence", r);
    CHECK((s->flags & DSS_F_EXPERIMENTAL) && device_shape_experimental("fx3", (ShapeRef)r), "ref %d: experimental flag", r);
    char buf[256]; device_shape_describe(s, buf, sizeof buf);
    CHECK(strstr(buf, "fx3/") && strstr(buf, "experimental") && strstr(buf, "source=mesence") && strstr(buf, "parent=gsu"), "ref %d: describe line '%s'", r, buf);
  }
  CHECK(device_shape_find("fx3", SHAPE_REF_BSNES, QM_SHAPE_INSN) == device_shape_find("fx3", SHAPE_REF_FPGA, QM_SHAPE_INSN), "bsnes and fpga share the MesenCE table");
  CHECK(!device_shape_experimental("gsu", SHAPE_REF_BSNES), "the Super FX itself is not experimental");
  { const char *notes = fx3_model_notes();
    CHECK(strstr(notes, "experimental: MesenCE-based, not verified against hardware or bsnes/fpga"), "model notes say experimental"); }

  /* the override list: by name, with kind and a citation each */
  unsigned no = 0; const Fx3Override *ov = fx3_overrides(&no);
  static const char *const want[] = {
    "FX3_CLOCK_X4", "FX3_STOP_R15_ZERO", "FX3_R15_READ_WHILE_RUNNING", "FX3_VCR_52", "FX3_MERGE_FIRMWARE_COMMANDS", "FX3_MERGE_C2P_NOP", "FX3_MERGE_CLEAR_A", "FX3_MERGE_CLEAR_B", "FX3_MERGE_CLEAR_C",
    "FX3_ROM_RANGE_3MIB", "FX3_CPU_NO_RON_RAN_CONFLICT", "FX3_GSU_STILL_WAITS_RON_RAN", "FX3_MEMORY_MAP", "FX3_REGISTERS_AT_7000", "FX3_CART_TYPE_17_18",
    "MESENCE_MULT_EXTRA", "MESENCE_FILL_THEN_HIT", "MESENCE_FILL_WAITS_BUFFER", "MESENCE_R14_BUFFER_AT_WRITE", "MESENCE_REGS_READ_WHILE_RUNNING_NON_FX3",
    "TABLE_NO_TRANSPARENT_PLOT", "TABLE_NO_RAM_BANK_FILL", "TABLE_NO_LINE_CROSSING_FETCH", "TABLE_RON_RAN_STALL_NOT_TIMED",
    "HW_CHUNKY_FRAMEBUFFER", "HW_FAST_PLOT", "HW_NO_FX_IRQ", "HW_NO_DEFINED_CYCLE_TIMING", "HW_C2P_FIRMWARE" };
  CHECK(no == sizeof want / sizeof *want, "override count %u", no);
  for (unsigned i = 0; i < no && i < sizeof want / sizeof *want; i++) {
    CHECK(!strcmp(ov[i].name, want[i]), "override %u is %s (want %s)", i, ov[i].name, want[i]);
    CHECK(ov[i].what && *ov[i].what && ov[i].source && *ov[i].source, "override %s has text and a citation", ov[i].name);
  }
  unsigned kinds[4] = { 0 }; for (unsigned i = 0; i < no; i++) kinds[ov[i].kind]++;
  CHECK(kinds[FX3_OV_BEHAVIOR] == 15 && kinds[FX3_OV_TIMING] == 5 && kinds[FX3_OV_COVERAGE] == 4 && kinds[FX3_OV_HARDWARE] == 5, "kinds %u/%u/%u/%u", kinds[0], kinds[1], kinds[2], kinds[3]);

  printf("fx3 shapes: %u checks, %u failures, hash %#llx, %u shapes, %u items\n", g_checks, g_fail, (unsigned long long)t->hash, t->nshape, t->npool);
  return g_fail != 0;
}
