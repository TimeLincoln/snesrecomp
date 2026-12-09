/*
 * cx4_mesence: the Cx4 instruction table of the mesence model (rules of MesenCE's Cx4::Exec, Cx4.Instructions.cpp:11-100, runner/src/snes/shapes/cx4_mesence.c) against
 *  1. an independent model typed here from the source functions (mc_model: Exec's switch, Branch/JSR/RTS/Skip/WAIT and the bus start of GetSourceValue / WriteRegister)
 *     run through MesenCE's own Step/bus machine (Cx4.cpp:108-128) on random programs: the starts of every instruction must equal what the table predicts, with the
 *     table-driven predictor of cx4_shapes_test.c;
 *  2. the parameters: a started access leaves a WAIT costing max(wait, 1) cycles (Step: a delay of <= 1 completes inside the starter's own step, Cx4.cpp:108-128),
 *     a page load is 512 byte reads of 1 + ROM wait each (Cx4.cpp:187-203, 251-263);
 *  3. every difference from the bsnes and fpga tables (probed from the leaf core), each labelled behavior or timing, counted and pinned;
 *  4. lookup, edges, registration, ratio 21,477,270 : 20,000,000, hash pin, mutations.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/cx4_shapes.h"
#include "snes/shapes/cx4_mesence.h"

#define GOLDEN_MESENCE 0x9927ca08bf7b3008ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 30) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* ---- the independent model: MesenCE's machine, one instruction at a time -------------------------------------------------------------------------------- */
typedef struct { int64_t cycle; unsigned bus_en, bus_delay; unsigned rom_delay, ram_delay; } Mc;
static void mc_step(Mc *m, unsigned cycles) {   /* Cx4.cpp:108-128 */
  if (m->bus_en) { if (m->bus_delay > cycles) m->bus_delay -= cycles; else { m->bus_en = 0; m->bus_delay = 0; } }
  m->cycle += cycles;
}
static void mc_bus(Mc *m, unsigned reg) {   /* GetSourceValue / WriteRegister, cases 0x2E and 0x2F (Cx4.Instructions.cpp:102-130, 171-205) */
  if ((reg & 0x7f) == 0x2e) { m->bus_en = 1; m->bus_delay = m->rom_delay; }
  if ((reg & 0x7f) == 0x2f) { m->bus_en = 1; m->bus_delay = m->ram_delay; }
}
/* Exec (11-100): op = (opCode >> 8) & 0xFC; flags decide the outcome of the conditional groups: bit0 branch/skip taken. Returns 1 when the opcode halts. */
static int mc_exec(Mc *m, uint16_t opCode, unsigned taken) {
  const unsigned op = (opCode >> 8) & 0xfc, p1 = (opCode >> 8) & 3, p2 = opCode & 0xff;
  int halt = 0;
  switch (op) {
    case 0x08: mc_step(m, 2); break;                                  /* Branch(true) */
    case 0x0c: case 0x10: case 0x14: case 0x18: if (taken) mc_step(m, 2); break;
    case 0x1c: if (m->bus_en) mc_step(m, m->bus_delay); break;        /* WAIT */
    case 0x24: if (taken) mc_step(m, 1); break;                       /* Skip */
    case 0x28: mc_step(m, 2); break;                                  /* JSR(true) */
    case 0x2c: case 0x30: case 0x34: case 0x38: if (taken) mc_step(m, 2); break;
    case 0x3c: mc_step(m, 2); break;                                  /* RTS */
    case 0x48: case 0x50: case 0x60: case 0x80: case 0x88: case 0x90: case 0x98: case 0xa0: case 0xa8: case 0xb0: case 0xb8:
    case 0xc0: case 0xc8: case 0xd0: case 0xd8: mc_bus(m, p2); break;   /* GetSourceValue(src) */
    case 0xe0: if (p1 < 2) mc_bus(m, p2); break;                       /* Store: WriteRegister(dst) for src 0 and 1 */
    case 0xfc: halt = 1; break;
    default: break;
  }
  mc_step(m, 1);
  return halt;
}

static uint64_t rng = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

int main(void) {
  const Cx4ShapeTable *mt = cx4_mesence_table();
  CHECK(mt != NULL, "table built");
  if (!mt) { printf("cx4 mesence: table missing\n"); return 1; }

  /* 1. every opcode and both outcomes against the model: own cycles, bus start, wait */
  for (unsigned op = 0; op < CX4_OPCODES; op++) {
    for (unsigned tk = 0; tk < 2; tk++) {
      Mc m = { 0, 0, 0, 5, 6 };
      const int halt = mc_exec(&m, (uint16_t)op, tk);
      const Cx4Shape *s = cx4_shape_lookup(mt, (uint16_t)op, tk);
      /* the cycles the model spent, not counting the WAIT stall (no access pending in this run: a WAIT costs its own step) */
      CHECK(s->cycles == m.cycle, "op %04X taken %u: cycles %u vs model %lld", op, tk, s->cycles, (long long)m.cycle);
      CHECK(s->halts == (unsigned)halt, "op %04X halts", op);
      CHECK(s->waits_bus == ((op >> 10) == 7), "op %04X waits", op);
      /* bus start: run the starter, then a WAIT, with distinct wait states: the WAIT's cost tells the source */
      Mc w = { 0, 0, 0, 5, 6 };
      mc_exec(&w, (uint16_t)op, tk);
      const int64_t after = w.cycle;
      mc_exec(&w, 0x1c00, 0);
      const int64_t wcost = w.cycle - after;
      unsigned src = 0;
      if (wcost > 1) src = wcost == 5 ? CX4_BUS_ROM : wcost == 6 ? CX4_BUS_RAM : 9;
      /* a starter that finishes inside its own step leaves nothing to wait for: not exercised with delays 5 and 6 */
      if ((op >> 10) == 7) src = 0;   /* a WAIT is not a starter */
      CHECK(s->bus_src == src, "op %04X bus source %u vs model %u (WAIT cost %lld)", op, s->bus_src, src, (long long)wcost);
    }
  }
  /* 2. parameters */
  for (unsigned ws = 0; ws < 8; ws++) {
    Mc m = { 0, 0, 0, ws, ws };
    mc_exec(&m, 0x602e, 0);
    const int64_t a = m.cycle; mc_exec(&m, 0x1c00, 0);
    CHECK((unsigned)(m.cycle - a) == mt->ref.bus_pending[CX4_BUS_ROM][ws] && mt->ref.bus_pending[CX4_BUS_ROM][ws] == (ws > 1 ? ws : 1), "ROM pending ws %u: %u vs model %lld", ws, mt->ref.bus_pending[CX4_BUS_ROM][ws], (long long)(m.cycle - a));
    Mc r = { 0, 0, 0, ws, ws };
    mc_exec(&r, 0x602f, 0);
    const int64_t b = r.cycle; mc_exec(&r, 0x1c00, 0);
    CHECK((unsigned)(r.cycle - b) == mt->ref.bus_pending[CX4_BUS_RAM][ws], "RAM pending ws %u", ws);
    CHECK(mt->ref.page_load[ws] == 512u * (1u + ws), "page load ws %u: %u", ws, mt->ref.page_load[ws]);
  }
  /* random programs: the instruction starts of the model (MesenCE's machine) against the table-driven predictor (the one of cx4_shapes_test.c) */
  for (unsigned trial = 0; trial < 400; trial++) {
    const unsigned wr = rnd() % 8, wa = rnd() % 8;
    Mc m = { 0, 0, 0, wr, wa };
    int64_t now = 0; unsigned pending = 0;
    for (unsigned i = 0; i < 40; i++) {
      uint16_t op = (uint16_t)rnd(); if (rnd() % 4 == 0) op = (uint16_t)((op & 0xff00) | (rnd() % 2 ? 0x2e : 0x2f)); if (rnd() % 5 == 0) op = 0x1c00;
      if (((op >> 8) & 0xfc) == 0xfc) op &= 0x03ff;   /* no STOP */
      const unsigned tk = rnd() & 1;
      CHECK(now == m.cycle, "trial %u instruction %u: start %lld vs model %lld", trial, i, (long long)now, (long long)m.cycle);
      mc_exec(&m, op, tk);
      const Cx4Shape *s = cx4_shape_lookup(mt, op, tk);
      now += 1; if (pending) pending = pending > 1 ? pending - 1 : 0;
      if (s->bus_src) pending = mt->ref.bus_pending[s->bus_src][s->bus_src == CX4_BUS_ROM ? wr : wa];
      if (s->waits_bus && pending) { now += pending; pending = 0; }
      if (s->cycles > 1) { const unsigned x = s->cycles - 1u; now += x; if (pending) pending = pending > x ? pending - x : 0; }
    }
  }

  /* 3. the difference from the bsnes and fpga tables */
  {
    const Cx4ShapeTable *tb = cx4_shape_table(SNES_TIMING_REF_BSNES), *tf = cx4_shape_table(SNES_TIMING_REF_FPGA);
    CHECK(tb && tf, "reference tables");
    for (unsigned r = 0; r < 2 && tb && tf; r++) {
      const Cx4ShapeTable *o = r ? tf : tb;
      unsigned dcyc = 0, dbus = 0, dwait = 0, dhalt = 0;
      for (unsigned op = 0; op < CX4_OPCODES; op++) for (unsigned tk = 0; tk < 2; tk++) {
        const Cx4Shape *a = cx4_shape_lookup(mt, (uint16_t)op, tk), *b = cx4_shape_lookup(o, (uint16_t)op, tk);
        dcyc += a->cycles != b->cycles; dbus += a->bus_src != b->bus_src; dwait += a->waits_bus != b->waits_bus; dhalt += a->halts != b->halts;
      }
      printf("cx4 mesence vs %s: %u opcode/outcome entries differ in cycles, %u in bus source, %u in WAIT, %u in HALT\n", r ? "fpga" : "bsnes", dcyc, dbus, dwait, dhalt);
      CHECK(dcyc == 0 && dwait == 0 && dhalt == 0, "cycles, WAIT and HALT equal the %s table", r ? "fpga" : "bsnes");
      /* BEHAVIOR: LD P,src (Load, dest 3, Cx4.Instructions.cpp:367-375) reads GetSourceValue(src) like every other destination, so $2E/$2F start a bus access; the old core's
       * LD P takes a 4-bit GPR index (cx4.c:716). 4 opcodes (632E 632F 63AE 63AF) x 2 outcomes; same in both references. */
      CHECK(dbus == 8, "bus source differs in 8 entries (LD P,$2E/$2F and the bit-7 forms): %u", dbus);
      for (unsigned i = 0; i < 4; i++) {
        static const uint16_t kLdP[4] = { 0x632E, 0x632F, 0x63AE, 0x63AF };
        const Cx4Shape *a = cx4_shape_lookup(mt, kLdP[i], 0), *b = cx4_shape_lookup(o, kLdP[i], 0);
        CHECK(a->bus_src == (i & 1 ? CX4_BUS_RAM : CX4_BUS_ROM) && b->bus_src == CX4_BUS_NONE, "LD P %04X: mesence starts a bus access, %s does not", kLdP[i], r ? "fpga" : "bsnes");
      }
      unsigned dp = 0, dl = 0;
      for (unsigned ws = 0; ws < 8; ws++) for (unsigned src = 1; src < 3; src++) dp += mt->ref.bus_pending[src][ws] != o->ref.bus_pending[src][ws];
      for (unsigned ws = 0; ws < 8; ws++) dl += mt->ref.page_load[ws] != o->ref.page_load[ws];
      /* TIMING: bsnes keeps an access pending ws + 1 cycles (14 values differ: ws 1-7 x ROM/RAM; at ws 0 both 1), fpga 8 at ws 0 (2 values) and the same as mesence otherwise;
       * the page load is 256 word reads on bsnes (half of mesence's 512 byte reads), equal to fpga. */
      CHECK(r ? (dp == 2 && dl == 0) : (dp == 14 && dl == 8), "%s: %u bus pending and %u page load values differ", r ? "fpga" : "bsnes", dp, dl);
      printf("cx4 mesence vs %s: %u bus pending values and %u page load values differ (timing)\n", r ? "fpga" : "bsnes", dp, dl);
    }
  }

  /* 4. descriptor, registration */
  const QmShapeTable *d = cx4_mesence_descriptor();
  CHECK(d && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "cx4"), "descriptor");
  for (unsigned op = 0; d && op < CX4_OPCODES; op += 97) {
    CHECK(d->lookup(d->table, op, CX4_X_TAKEN) == cx4_shape_lookup(mt, (uint16_t)op, CX4_X_TAKEN), "lookup %04X", op);
    for (unsigned tk = 0; tk < 2; tk++) {   /* step edges: the instruction start (any event), a "not cuttable" row inside an instruction with an extra Step, WAIT's runtime row */
      unsigned n = 99; const QmEdge *e = d->edges(d->table, op, tk ? CX4_X_TAKEN : 0, &n);
      const Cx4Shape *sh = cx4_shape_lookup(mt, (uint16_t)op, tk ? CX4_X_TAKEN : 0);
      const unsigned want = 1u + (sh->cycles > 1) + ((op >> 10) == 7);
      CHECK(e && n == want, "edges %04X/%u: %u rows, want %u", op, tk, n, want);
      if (!e || n != want) continue;
      unsigned i = 0;
      CHECK(e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "edge %04X row 0", op); i++;
      if (sh->cycles > 1) { CHECK(e[i].offset == (uint32_t)((sh->cycles - 1u) * 21477270ull / 20000000ull) && e[i].cut_mask == 0 && e[i].flags == 0, "edge %04X inside-instruction row", op); i++; }
      if ((op >> 10) == 7) CHECK(e[i].cut_mask == 0 && e[i].flags == QM_EDGE_RUNTIME, "edge %04X WAIT runtime row", op);
    }
    CHECK(d->length(d->table, op, 0) == (uint32_t)chip_to_master_floor(&cx4_mesence_ratio, cx4_shape_lookup(mt, (uint16_t)op, 0)->cycles), "length %04X", op);
  }
  CHECK(d->lookup(d->table, CX4_OPCODES, 0) == NULL, "lookup out of range");
  CHECK(cx4_mesence_ratio.master_num == 21477270u && cx4_mesence_ratio.master_den == 20000000u, "ratio (Cx4.cpp:58 20,000,000 against SnesConsole.cpp:214)");
  device_shape_registry_clear();
  CHECK(cx4_mesence_register() == 0, "register");
  const DeviceShapeSet *set = device_shape_set("cx4", SHAPE_REF_MESENCE);
  CHECK(set->tables[QM_SHAPE_INSN] == d && (set->flags & DSS_F_EXPERIMENTAL) && set->source && !strcmp(set->source, "mesence"), "set");
  CHECK(set->ratio.master_num == 21477270u && set->ratio.master_den == 20000000u, "set ratio");
  CHECK(device_shape_find("cx4", SHAPE_REF_BSNES, QM_SHAPE_INSN) == NULL && device_shape_find("cx4", SHAPE_REF_FPGA, QM_SHAPE_INSN) == NULL, "other models untouched");
  CHECK(cx4_mesence_hash(cx4_mesence_full()) == d->hash && d->hash == GOLDEN_MESENCE, "hash %#llx", (unsigned long long)d->hash);
  Cx4ShapeTable *m2 = malloc(sizeof *m2); memcpy(m2, mt, sizeof *m2);
  m2->ref.page_load[3]++;
  CHECK(cx4_shape_table_hash(m2) != mt->hash, "page load mutation changes hash");
  memcpy(m2, mt, sizeof *m2); m2->ref.bus_pending[CX4_BUS_RAM][4]++;
  CHECK(cx4_shape_table_hash(m2) != mt->hash, "bus pending mutation changes hash");
  memcpy(m2, mt, sizeof *m2); m2->index[0x2800][0] = m2->index[0x0000][0];
  CHECK(cx4_shape_table_hash(m2) != mt->hash, "index mutation changes hash");
  free(m2);
  { Cx4MesenceTable *w = malloc(sizeof *w); memcpy(w, cx4_mesence_full(), sizeof *w);
    w->base.edge[w->base.index[0x0800][0]][1].cut_mask = QM_ANY_EVENT;
    CHECK(cx4_mesence_hash(w) != d->hash, "edge mask mutation changes hash");
    free(w); }
  printf("cx4 mesence: %u checks, %u failures\n", g_checks, g_fail);
  return g_fail != 0;
}
