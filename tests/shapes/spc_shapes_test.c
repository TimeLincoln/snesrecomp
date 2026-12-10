/*
 * spc_shapes: the SPC700 shape table equals the core.
 *
 * Every opcode runs on the real core (fast and general variant) from random state; the table's cycle count, accesses
 * (hardware cycle, read/write, class) and length must equal what the core did. The table is also compared with the S-SMP
 * bus patterns of spc_bus_expected.inc (measured on the FPGA's SMP; an independent source, so disagreements are listed),
 * each timing reference has its own descriptor and pinned hash, and mutations of the table must be caught.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "snes/apu.h"
#include "snes/dsp.h"
#include "snes/dsp_shadow.h"
#include "snes/snes.h"
#include "snes/spc.h"
#include "snes/shapes/spc_shapes.h"
#include "snes/queue/qm_unit.h"
#include "spc_host_stubs.h"

#define GOLDEN_BSNES 0x6a6794b234561996ull   /* re-pinned when the bsnes entries took the bsnes step order and again for the timer phase 2 (APU-03); update only when the entries or step rows change on purpose */
#define GOLDEN_FPGA  0x47e551d4ae0100b3ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static int same_shape(const SpcShape *a, const SpcShape *b) {
  if (a->cycles != b->cycles || a->len != b->len || a->n_acc != b->n_acc) return 0;
  for (unsigned i = 0; i < a->n_acc; i++)
    if (a->acc[i].cycle != b->acc[i].cycle || a->acc[i].write != b->acc[i].write || a->acc[i].cls != b->acc[i].cls) return 0;
  return 1;
}

/* The bus calls of every opcode as bsnes' SPC700 makes them (R read, W write, I idle; one SMP step each, a read at $F4-$F7 two half steps):
 * the step list of sfc/smp/memory.cpp:12-35 over processor/spc700, produced by tools/shapes/spc_bsnes_steps.cpp from a run of that code. */
static const char *const kSteps[256][2] = {
#include "snes/shapes/spc_bsnes_steps.inc"
};
#define ANN QM_EVENT_BIT(QM_EVENT_ANNOUNCE)

/* Expected step rows from the step list alone (not from the table's own edge code): a row at the start of every step (SPC cycle: floor(k * ratio));
 * bsnes adds a runtime row at the middle of every read step (the half step of a $F4-$F7 read: step(wait >> 1), access, step(wait >> 1)).
 * Row 0 is the instruction boundary where the core stops (every event kind); the inner rows are cut only by what publication serves (an announcement,
 * observed at the access through the port queue, apu.c apu_drainPortQueueTo); the half rows are runtime rows, empty. */
static unsigned expect_rows(int bsnes, const char *steps, QmEdge *out) {
  unsigned n = 0; const unsigned len = (unsigned)strlen(steps);
  for (unsigned c = 0; c < len; c++) {
    out[n++] = (QmEdge){ (uint32_t)(c * 44671ull / 2136ull), c == 0 ? QM_ANY_EVENT : ANN, 0, c == 0 ? QM_EDGE_MEMBER_END : 0u };
    if (bsnes && steps[c] == 'R') out[n++] = (QmEdge){ (uint32_t)((2ull * c + 1) * 44671ull / (2ull * 2136ull)), 0, 0, QM_EDGE_RUNTIME };
  }
  return n;
}

typedef struct { uint8_t op; char var; uint8_t cycles; const char *acc; } BusCase;
static const BusCase kBus[] = {
#include "spc_bus_expected.inc"
};

static void format_shape(const SpcShape *s, char *out, size_t size) {
  /* "cycle r|w" sorted by cycle, as the expected file prints it (address omitted) */
  SpcAccess a[SPC_SHAPE_MAX_ACC]; memcpy(a, s->acc, sizeof a);
  for (unsigned i = 1; i < s->n_acc; i++) { SpcAccess k = a[i]; unsigned j = i; for (; j && a[j - 1].cycle > k.cycle; j--) a[j] = a[j - 1]; a[j] = k; }
  size_t len = 0; out[0] = 0;
  for (unsigned i = 0; i < s->n_acc; i++) len += (size_t)snprintf(out + len, size - len, "%s%u%c", i ? " " : "", a[i].cycle, a[i].write ? 'w' : 'r');
}
static void strip_addr(const char *in, char *out, size_t size) {   /* "0r0200 3w01F0" -> "0r 3w" */
  size_t len = 0; out[0] = 0;
  while (*in) {
    unsigned cyc; char rw; int used;
    if (sscanf(in, "%u%c%*4x%n", &cyc, &rw, &used) < 2) break;
    len += (size_t)snprintf(out + len, size - len, "%s%u%c", len ? " " : "", cyc, rw);
    in += used; while (*in == ' ') in++;
  }
}

int main(void) {
  Apu *apu = apu_init();
  apu_reset(apu);
  const SpcShapeTable *t = spc_shape_table();
  CHECK(t != NULL, "table built");
  if (!t) return 1;

  /* 1. random state: table == core, both core variants, 40 trials per opcode */
  uint64_t rng = 0x243f6a8885a308d3ull;
  for (unsigned op = 0; op < 256; op++)
    for (unsigned trial = 0; trial < 40; trial++)
      for (int general = 0; general < 2; general++) {
        spc_shape_probe_setup(apu, (uint8_t)op, &rng);
        const uint16_t pc = apu->spc->pc; const uint8_t sp = apu->spc->sp;
        SpcProbeLog log; const int cycles = spc_shape_probe_run(apu, general, &log);
        SpcShape got; spc_shape_probe_classify(&log, pc, sp, cycles, &got);
        const unsigned taken = (t->mask[op] && cycles == t->shape[op][1].cycles && cycles != t->shape[op][0].cycles) ? 1u : 0u;
        const SpcShape *want = spc_shape_lookup(t, (uint8_t)op, taken);
        CHECK(same_shape(&got, want), "op %02X trial %u %s: core %d cycles/%u acc, table %d/%u", op, trial, general ? "general" : "fast", got.cycles, got.n_acc, want->cycles, want->n_acc);
        CHECK(cycles == want->cycles, "op %02X cycles %d vs %d", op, cycles, want->cycles);
      }

  /* 2. the independent bench data (FPGA SMP): cycle counts and access cycles */
  unsigned disagree = 0;
  for (size_t i = 0; i < sizeof kBus / sizeof kBus[0]; i++) {
    const BusCase *c = &kBus[i];
    if (c->var == 'p' || c->var == 'x') continue;   /* same shape, other addresses */
    if (c->var == 'b' && t->mask[c->op]) continue;  /* the bench's default setup of a branch is one of its two outcomes: t and n cover it */
    const unsigned taken = c->var == 't';
    const SpcShape *s = spc_shape_lookup(t, c->op, taken);
    char a[128], b[128]; format_shape(s, a, sizeof a); strip_addr(c->acc, b, sizeof b);
    if (s->cycles != c->cycles || strcmp(a, b)) { disagree++; printf("bench disagreement op %02X %c: table %u cycles \"%s\", bench %u \"%s\"\n", c->op, c->var, s->cycles, a, c->cycles, b); }
  }
  CHECK(disagree == 0, "%u bench disagreements", disagree);

  /* 3. mask: exactly the branches vary */
  unsigned nbranch = 0;
  for (unsigned op = 0; op < 256; op++) {
    const int varies = t->shape[op][0].cycles != t->shape[op][1].cycles;
    CHECK(varies == (t->mask[op] != 0), "op %02X mask", op);
    nbranch += varies;
    if (varies) CHECK(t->shape[op][1].cycles == t->shape[op][0].cycles + 2, "op %02X taken adds 2", op);
  }
  CHECK(nbranch == 8 + 16 + 4, "branch opcodes %u", nbranch);

  /* the assumptions the hand-written code makes of the table: apu.c apu_holdOpcode treats an opcode as fitting whole inside 16 cycles,
   * spc.h cycTick[16] holds one tick count per cycle, spc_accessCycleTab has 6 slots */
  for (unsigned op = 0; op < 256; op++)
    for (unsigned k = 0; k < 2; k++) {
      CHECK(t->shape[op][k].cycles <= 16 && t->shape[op][k].n_acc <= 6, "op %02X exceeds apu.c's 16-cycle/6-access assumptions", op);
      for (unsigned i = 0; i < t->shape[op][k].n_acc; i++) CHECK(t->shape[op][k].acc[i].cycle < t->shape[op][k].cycles, "op %02X access beyond its cycles", op);
    }

  /* 4. references: shared entries, own parameters, own pinned hash */
  const QmShapeTable *db = spc_shape_descriptor(SNES_TIMING_REF_BSNES), *df = spc_shape_descriptor(SNES_TIMING_REF_FPGA);
  CHECK(db && df && db != df && ((const SpcRefView *)db->table)->t == t && ((const SpcRefView *)df->table)->t == t, "descriptors share storage");
  CHECK(db->hash != df->hash, "references hash differently (timer phase)");
  CHECK(db->hash == GOLDEN_BSNES, "bsnes hash %#llx", (unsigned long long)db->hash);
  CHECK(df->hash == GOLDEN_FPGA, "fpga hash %#llx", (unsigned long long)df->hash);
  CHECK(spc_shape_ref_params(t, SNES_TIMING_REF_BSNES)->timer_phase == 2 && spc_shape_ref_params(t, SNES_TIMING_REF_FPGA)->timer_phase == 1, "timer phase");
  CHECK(spc_shape_ref_params(t, SNES_TIMING_REF_BSNES)->stopped_cycles == 1, "stopped step");
  CHECK(db->count == 256 + nbranch && db->cls == QM_SHAPE_INSN && !strcmp(db->name, "spc700"), "descriptor fields (count %u)", db->count);

  /* 5. descriptor ops: lookup, length, edges */
  for (unsigned op = 0; op < 256; op++) {
    const SpcShape *s = db->lookup(db->table, op, SPC_X_TAKEN);
    CHECK(s && s == spc_shape_lookup_ref(t, SNES_TIMING_REF_BSNES, (uint8_t)op, SPC_X_TAKEN) && df->lookup(df->table, op, SPC_X_TAKEN) == spc_shape_lookup(t, (uint8_t)op, SPC_X_TAKEN), "lookup %02X", op);
    const uint32_t len = db->length(db->table, op, 0);
    CHECK(len == chip_to_master_floor(&spc_shape_ratio, t->shape[op][0].cycles), "length %02X", op);
  }
  CHECK(db->lookup(db->table, 256, 0) == NULL, "lookup out of range");
  CHECK(db->edges(db->table, 256, 0, &(unsigned){ 0 }) == NULL, "edges out of range");

  /* 5b. step rows (spec 5.3 STEP EDGES): an edge row at every step boundary of every opcode and outcome, per reference, against the step list */
  /* The table of each reference against bsnes' bus calls (the step list):
   *  bsnes: the table takes bsnes' values (a user decision), so every access sits on the step of its kind in bsnes' call order, and the writes are exactly
   *    the W steps (a read may fall on any R step: bsnes' dummy reads make no access in the core);
   *  fpga: the hardware cycle numbering of the MiSTer microcode (facts/smp-fpga-sim.md: "each opcode's accesses fall on fixed cycles of the opcode", bench-pinned
   *    by spc_bus_expected.inc), which orders the internal cycles of kOrderDiffers' opcodes differently from bsnes' call order (CALL: writes on cycles 3,4 vs
   *    idle then 4,5); those are exactly the opcodes that differ. */
  static const uint8_t kOrderDiffers[] = { 0x03, 0x13, 0x23, 0x2e, 0x33, 0x3f, 0x43, 0x53, 0x63, 0x6f, 0x73, 0x7f, 0x83, 0x93, 0xa3, 0xb3, 0xc3, 0xce, 0xd3, 0xde, 0xe3, 0xee, 0xf3 };
  uint8_t differs[256], moved[256]; memset(differs, 0, sizeof differs); memset(moved, 0, sizeof moved);
  unsigned rows_total[2] = { 0, 0 }, inner_cut[2] = { 0, 0 }, runtime_rows = 0;
  for (unsigned r = 0; r < 2; r++) {
    const QmShapeTable *d = r ? df : db;
    for (unsigned op = 0; op < 256; op++)
      for (unsigned k = 0; k < 2; k++) {
        const unsigned extras = k ? SPC_X_TAKEN : 0, outcome = (k && t->mask[op]) ? 1u : 0u;
        const SpcShape *s = d->lookup(d->table, op, extras);
        const char *steps = kSteps[op][outcome];
        CHECK(strlen(steps) == s->cycles, "op %02X outcome %u: %zu bsnes steps, table %u cycles", op, outcome, strlen(steps), s->cycles);
        unsigned tw = 0, tr = 0, sw = 0, sr = 0, onsteps = 1, used[16] = { 0 }, twice = 0;
        for (unsigned a = 0; a < s->n_acc; a++) {
          tw += s->acc[a].write; tr += !s->acc[a].write;
          onsteps &= s->acc[a].cycle < strlen(steps) && steps[s->acc[a].cycle] == (s->acc[a].write ? 'W' : 'R');
          twice += s->acc[a].cycle < 16 && used[s->acc[a].cycle]++;
        }
        for (unsigned c = 0; c < strlen(steps); c++) { sw += steps[c] == 'W'; sr += steps[c] == 'R'; }
        CHECK(tw == sw && tr <= sr && !twice, "op %02X outcome %u: table %u writes %u reads, bsnes %u writes %u reads", op, outcome, tw, tr, sw, sr);
        if (r == SNES_TIMING_REF_BSNES) {   /* the same accesses in the same order as the hardware entry; only the steps differ, and only for kOrderDiffers' opcodes */
          const SpcShape *hw = spc_shape_lookup(t, (uint8_t)op, extras);
          int same_acc = s->n_acc == hw->n_acc && s->cycles == hw->cycles && s->len == hw->len;
          for (unsigned a = 0; same_acc && a < s->n_acc; a++) same_acc = s->acc[a].write == hw->acc[a].write && s->acc[a].cls == hw->acc[a].cls;
          CHECK(same_acc, "op %02X outcome %u: bsnes entry has other accesses than the hardware entry", op, outcome);
          if (!same_shape(s, hw)) moved[op] = 1;
        }
        if (r == SNES_TIMING_REF_BSNES) CHECK(onsteps, "op %02X outcome %u: bsnes table access not on the step of its kind in bsnes' call order \"%s\"", op, outcome, steps);
        else if (!onsteps) differs[op] = 1;
        QmEdge want[40]; const unsigned nw = expect_rows(r == SNES_TIMING_REF_BSNES, steps, want);
        unsigned n = 0; const QmEdge *e = d->edges(d->table, op, extras, &n);
        CHECK(e && n == nw, "op %02X %s outcome %u: %u rows, expected %u", op, r ? "fpga" : "bsnes", outcome, n, nw);
        for (unsigned i = 0; e && i < n && i < nw; i++) {
          CHECK(e[i].offset == want[i].offset && e[i].cut_mask == want[i].cut_mask && e[i].back == want[i].back && e[i].flags == want[i].flags,
                "op %02X %s outcome %u row %u: {%u,%llx,%u,%u} expected {%u,%llx,%u,%u}", op, r ? "fpga" : "bsnes", outcome, i, e[i].offset,
                (unsigned long long)e[i].cut_mask, e[i].back, e[i].flags, want[i].offset, (unsigned long long)want[i].cut_mask, want[i].back, want[i].flags);
          if (i && e[i].offset <= e[i - 1].offset) CHECK(0, "op %02X rows not ascending", op);
        }
        rows_total[r] += n; for (unsigned i = 1; i < n; i++) inner_cut[r] += e[i].cut_mask != 0;
        if (r == 0) for (unsigned i = 0; i < n; i++) runtime_rows += (e[i].flags & QM_EDGE_RUNTIME) != 0;
      }
  }
  { uint8_t listed[256]; memset(listed, 0, sizeof listed); for (unsigned i = 0; i < sizeof kOrderDiffers; i++) listed[kOrderDiffers[i]] = 1;
    for (unsigned op = 0; op < 256; op++) CHECK(listed[op] == differs[op], "op %02X: fpga access placement vs bsnes' call order %s, list says %s", op, differs[op] ? "differs" : "agrees", listed[op] ? "differs" : "agrees");
    for (unsigned op = 0; op < 256; op++) CHECK(listed[op] == moved[op], "op %02X: bsnes entry %s the hardware entry, list says %s", op, moved[op] ? "differs from" : "equals", listed[op] ? "differs" : "equals"); }
  printf("spc step rows (opcode x outcome): bsnes %u (%u runtime half-step rows), fpga %u; inner rows with a cut_mask: bsnes %u, fpga %u\n",
         rows_total[0], runtime_rows, rows_total[1], inner_cut[0], inner_cut[1]);

  /* 5c. blocks compose from the rows: a block's rows equal its members' rows concatenated (offsets shifted by the lengths of the members before) */
  {
    static const uint8_t kBlock[] = { 0x8f, 0x2d, 0xe8, 0x10, 0xc4, 0x3f, 0x00, 0xd0, 0x1d, 0xbb };   /* mixed: mov, push, branches, call, nop, inc, address modes */
    QmBlockMember mem[sizeof kBlock]; for (unsigned i = 0; i < sizeof kBlock; i++) mem[i] = (QmBlockMember){ kBlock[i], 0x200u + i, 0 };
    const QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, mem, (uint16_t)sizeof kBlock };
    for (unsigned r = 0; r < 2; r++) {
      const QmShapeTable *d = r ? df : db;
      QmEdge out[256]; uint64_t blen = 0;
      const unsigned nc = qm_block_compose_edges(d, &def, 0, out, 256, &blen, NULL);
      QmEdge cat[256]; unsigned k = 0; uint64_t off = 0;
      for (unsigned i = 0; i < sizeof kBlock; i++) {
        unsigned n = 0; const QmEdge *e = d->edges(d->table, kBlock[i], 0, &n);
        for (unsigned j = 0; j < n; j++) { cat[k] = e[j]; cat[k].offset = (uint32_t)(off + e[j].offset); k++; }
        off += d->length(d->table, kBlock[i], 0);
      }
      CHECK(nc == k && blen == off, "block (%s): %u composed rows, %u concatenated; length %llu vs %llu", r ? "fpga" : "bsnes", nc, k, (unsigned long long)blen, (unsigned long long)off);
      for (unsigned i = 0; i < nc && i < k; i++) CHECK(!memcmp(&out[i], &cat[i], sizeof out[i]), "block (%s) row %u differs", r ? "fpga" : "bsnes", i);
      CHECK(k > sizeof kBlock, "block has step rows beyond member starts");
    }
  }
  const DeviceShapeSet *set = spc_shape_set(SNES_TIMING_REF_FPGA);
  CHECK(set->tables[QM_SHAPE_INSN] == df && !set->tables[QM_SHAPE_DMA] && !set->tables[QM_SHAPE_HALT] && set->ref == SNES_TIMING_REF_FPGA, "set");

  /* 6. mutations are caught (the checks above compare every field) */
  SpcShapeTable *m = malloc(sizeof *m); memcpy(m, t, sizeof *m);
  m->shape_bsnes[0x8f][0].acc[1].cycle ^= 1;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) != db->hash && spc_shape_table_hash(m, SNES_TIMING_REF_FPGA) == df->hash, "bsnes access cycle mutation changes the bsnes hash only");
  memcpy(m, t, sizeof *m); m->shape[0x8f][0].acc[1].cycle ^= 1;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_FPGA) != df->hash && spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) == db->hash, "hardware access cycle mutation changes the fpga hash only");
  memcpy(m, t, sizeof *m); m->shape[0x00][0].cycles++; m->shape_bsnes[0x00][0].cycles++;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) != db->hash, "cycle mutation changes hash");
  CHECK(!same_shape(&m->shape[0][0], &t->shape[0][0]), "same_shape sees a cycle change");
  memcpy(m, t, sizeof *m); m->edge[SNES_TIMING_REF_BSNES][0x8f][0].e[1].offset++;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) != db->hash, "edge offset mutation changes the bsnes hash");
  memcpy(m, t, sizeof *m); m->edge[SNES_TIMING_REF_FPGA][0x8f][0].e[1].cut_mask = 0;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_FPGA) != df->hash, "edge cut_mask mutation changes the fpga hash");
  memcpy(m, t, sizeof *m); m->edge[SNES_TIMING_REF_FPGA][0x8f][0].e[1].flags ^= 1;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_FPGA) != df->hash, "edge flags mutation changes the fpga hash");
  memcpy(m, t, sizeof *m); m->edge[SNES_TIMING_REF_BSNES][0x8f][0].n--;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) != db->hash, "row count mutation changes the bsnes hash");
  memcpy(m, t, sizeof *m); m->edge[SNES_TIMING_REF_BSNES][0x8f][0].e[1].offset++;   /* the other reference's rows do not enter this hash */
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_FPGA) == df->hash, "bsnes rows do not enter the fpga hash");
  memcpy(m, t, sizeof *m);
  free(m);

  /* 7. a rebuilt table is identical (deterministic) */
  SpcShapeTable *t2 = spc_shape_table_build();
  CHECK(t2 && !memcmp(t2->shape, t->shape, sizeof t->shape) && spc_shape_table_hash(t2, SNES_TIMING_REF_BSNES) == db->hash, "rebuild identical");
  spc_shape_table_free(t2);

  printf("spc shapes: %u checks, %u failures, hashes bsnes %#llx fpga %#llx\n", g_checks, g_fail, (unsigned long long)db->hash, (unsigned long long)df->hash);
  return g_fail != 0;
}
