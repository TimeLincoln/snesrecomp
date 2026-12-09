/*
 * cx4_shapes: the Cx4 shape table equals the core, per timing reference.
 *
 * Random programs (any opcode of the straight-line kind, random wait states) run on the real core; the start of every instruction
 * must equal what the table predicts (own cycles, WAIT stalls for the pending bus access, page load before the first fetch). Branch
 * outcomes are checked against the pair of entries. Each reference has its own descriptor and pinned hash; the known bsnes/fpga
 * differences (bus access cost at wait state 0, page load length) must show in the tables.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "snes/shapes/cx4_shapes.h"

#define GOLDEN_BSNES 0x818f93e7d84b7ee8ull
#define GOLDEN_FPGA  0xe39e2b26b3e1ce67ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static uint64_t rng = 0x9e3779b97f4a7c15ull;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 7; rng ^= rng << 17; return (uint32_t)(rng >> 16); }

/* straight-line opcodes only: no jump, call, return, skip, halt (groups 2-6, 9, 0A-0F, 3F) */
static int straight(uint16_t op) {
  const unsigned g = op >> 10;
  return !((g >= 2 && g <= 6) || g == 9 || (g >= 0x0a && g <= 0x0f) || g == 0x3f);
}

/* the table-driven model of a program's instruction starts */
static void predict(const Cx4ShapeTable *t, const uint16_t *prog, unsigned n, unsigned ws_rom, unsigned ws_ram, int64_t *starts) {
  int64_t now = 0;
  unsigned pending = 0;
  for (unsigned i = 0; i < n; i++) {
    starts[i] = now;
    if (i == 0) now += t->ref.page_load[ws_rom];   /* the first fetch loads the page */
    const Cx4Shape *s = cx4_shape_lookup(t, prog[i], 0);
    unsigned step1 = 1;
    now += step1; if (pending) pending = pending > step1 ? pending - step1 : 0;
    if (s->bus_src) pending = t->ref.bus_pending[s->bus_src][s->bus_src == CX4_BUS_ROM ? ws_rom : ws_ram];
    if (s->waits_bus && pending) { now += pending; pending = 0; }
    if (s->cycles > 1) { const unsigned x = s->cycles - 1u; now += x; if (pending) pending = pending > x ? pending - x : 0; }
  }
}

static void check_ref(SnesTimingRef ref, unsigned long long golden) {
  const Cx4ShapeTable *t = cx4_shape_table(ref);
  const char *nm = ref == SNES_TIMING_REF_FPGA ? "fpga" : "bsnes";
  CHECK(t != NULL, "%s table built", nm);
  if (!t) return;
  CHECK(t->hash == golden, "%s hash %#llx", nm, (unsigned long long)t->hash);

  /* random straight-line programs */
  for (unsigned trial = 0; trial < 300; trial++) {
    uint16_t prog[24]; const unsigned n = 12 + rnd() % 12;
    for (unsigned i = 0; i < n; i++) {
      uint16_t op; do { op = (uint16_t)rnd(); if (rnd() % 4 == 0) op = (uint16_t)((op & 0xff00) | (rnd() % 2 ? 0x2e : 0x2f)); } while (!straight(op));
      if (rnd() % 6 == 0) op = 0x1c00;   /* WAIT */
      prog[i] = op;
    }
    const unsigned wr = rnd() % 8, wa = rnd() % 8;
    int64_t got[24], want[24];
    const unsigned k = cx4_shape_probe_starts(ref, prog, n, wr, wa, got, n);
    predict(t, prog, n, wr, wa, want);
    CHECK(k == n, "%s trial %u: only %u of %u instructions started", nm, trial, k, n);
    for (unsigned i = 0; i < k; i++)
      if (got[i] != want[i]) { CHECK(0, "%s trial %u ws %u/%u: instruction %u op %04X starts at %lld, table says %lld", nm, trial, wr, wa, i, prog[i], (long long)got[i], (long long)want[i]); break; }
  }

  /* branch outcomes: an always-taken jump and a not-taken conditional differ by the entry's taken extra */
  const uint16_t cond[] = { 0x0c00, 0x1000, 0x1400, 0x1800 };   /* JMP EQ/GE/MI/VS: z c n v after reset are 0 -> not taken */
  for (unsigned i = 0; i < 4; i++) {
    uint16_t prog[5] = { 0x0000, cond[i] | 0x10, 0x0000, 0x0000, 0x0000 };
    int64_t got[5]; cx4_shape_probe_starts(ref, prog, 5, 3, 3, got, 3);
    const Cx4Shape *nt = cx4_shape_lookup(t, prog[1], 0);
    CHECK(got[2] - got[1] == nt->cycles, "%s not-taken cond jump %04X: %lld vs %u", nm, prog[1], (long long)(got[2] - got[1]), nt->cycles);
    CHECK(cx4_shape_lookup(t, prog[1], CX4_X_TAKEN)->cycles == nt->cycles + 2u, "%s taken jump adds 2", nm);
  }
  { uint16_t prog[5] = { 0, 0x0810 /* JMP imm (group 2, far 0) */, 0, 0, 0 };
    int64_t got[3]; cx4_shape_probe_starts(ref, prog, 5, 3, 3, got, 3);
    CHECK(got[2] - got[1] == cx4_shape_lookup(t, 0x0810, CX4_X_TAKEN)->cycles, "%s unconditional jump cost", nm); }

  /* a far jump to a page that is not cached makes the next fetch load it: the page load precedes that instruction's own cycle */
  { uint16_t prog[8] = { 0, 0x6701 /* LD P,#1 */, 0x0a10 /* JMP far */, 0, 0, 0, 0, 0 };
    int64_t got[6]; cx4_shape_probe_starts(ref, prog, 8, 2, 2, got, 5);
    CHECK(got[3] - got[2] == cx4_shape_lookup(t, 0x0a10, CX4_X_TAKEN)->cycles, "%s far jump cost", nm);
    CHECK(got[4] - got[3] == 1 + t->ref.page_load[2], "%s far jump target page load: %lld", nm, (long long)(got[4] - got[3])); }

  /* every opcode is covered, masks agree with the entries */
  unsigned varies = 0, starters = 0, waits = 0, halts = 0;
  for (unsigned op = 0; op < CX4_OPCODES; op++) {
    const Cx4Shape *a = cx4_shape_lookup(t, (uint16_t)op, 0), *b = cx4_shape_lookup(t, (uint16_t)op, CX4_X_TAKEN);
    CHECK(a && b, "entry %04X", op);
    if (!a || !b) continue;
    CHECK((a->cycles != b->cycles) == (t->mask[op] != 0), "mask %04X", op);
    /* cx4.c cx4_step_may_drop (the signal wait's hold) treats only HALT (group 3F) as an instruction that can end the run */
    CHECK((a->halts != 0) == ((op >> 10) == 0x3f), "halts %04X", op);
    varies += t->mask[op] != 0; starters += a->bus_src != 0; waits += a->waits_bus; halts += a->halts;
  }
  CHECK(varies > 0 && starters > 0 && waits == 1024 && halts == 1024, "%s counts: varies %u starters %u waits %u halts %u", nm, varies, starters, waits, halts);

  const QmShapeTable *d = cx4_shape_descriptor(ref);
  CHECK(d && d->hash == t->hash && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "cx4") && d->table == t, "%s descriptor", nm);
  unsigned ne = 0; const QmEdge *e = d->edges(d->table, 0x6400, 0, &ne);
  CHECK(e && ne == 1 && e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "edges");
  CHECK(d->lookup(d->table, 0x10000, 0) == NULL, "lookup out of range");
  CHECK(d->length(d->table, 0x0000, 0) == chip_to_master_floor(&cx4_shape_ratio, 1), "length of NOP");
  DeviceShapeSet *set = cx4_shape_set(ref);
  CHECK(set->tables[QM_SHAPE_INSN] == d && set->ref == ref, "set");
}

int main(void) {
  check_ref(SNES_TIMING_REF_BSNES, GOLDEN_BSNES);
  check_ref(SNES_TIMING_REF_FPGA, GOLDEN_FPGA);
  const Cx4ShapeTable *b = cx4_shape_table(SNES_TIMING_REF_BSNES), *f = cx4_shape_table(SNES_TIMING_REF_FPGA);
  if (b && f) {
    /* the known differences (docs: facts/cx4-fpga-sim.md): page load 512 vs 256 reads; bus cost at wait state 0 wraps to 8 on fpga */
    for (unsigned ws = 0; ws < 8; ws++) {
      CHECK(b->ref.page_load[ws] == 256u * (ws + 1), "bsnes page load ws %u = %u", ws, b->ref.page_load[ws]);
      CHECK(f->ref.page_load[ws] == 512u * (ws + 1), "fpga page load ws %u = %u", ws, f->ref.page_load[ws]);
      CHECK(b->ref.bus_pending[CX4_BUS_ROM][ws] == ws + 1, "bsnes bus ws %u", ws);
      CHECK(f->ref.bus_pending[CX4_BUS_ROM][ws] == (ws ? ws : 8), "fpga bus ws %u", ws);
    }
    CHECK(b->hash != f->hash, "hashes differ");
    CHECK(!memcmp(b->index, f->index, sizeof b->index) , "per-opcode entries identical across references");
  }
  printf("cx4 shapes: %u checks, %u failures, bsnes %#llx fpga %#llx\n", g_checks, g_fail, b ? (unsigned long long)b->hash : 0ull, f ? (unsigned long long)f->hash : 0ull);
  return g_fail != 0;
}
