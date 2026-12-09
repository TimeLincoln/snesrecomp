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
#include "spc_host_stubs.h"

#define GOLDEN_BSNES 0x3655c7dbb169ab65ull   /* pinned below once generated; update only when the core's cycle sequences change on purpose */
#define GOLDEN_FPGA  0x371ae3dbb21122afull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 25) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

static int same_shape(const SpcShape *a, const SpcShape *b) {
  if (a->cycles != b->cycles || a->len != b->len || a->n_acc != b->n_acc) return 0;
  for (unsigned i = 0; i < a->n_acc; i++)
    if (a->acc[i].cycle != b->acc[i].cycle || a->acc[i].write != b->acc[i].write || a->acc[i].cls != b->acc[i].cls) return 0;
  return 1;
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
  CHECK(db && df && db != df && db->table == df->table, "descriptors share storage");
  CHECK(db->hash != df->hash, "references hash differently (timer phase)");
  CHECK(db->hash == GOLDEN_BSNES, "bsnes hash %#llx", (unsigned long long)db->hash);
  CHECK(df->hash == GOLDEN_FPGA, "fpga hash %#llx", (unsigned long long)df->hash);
  CHECK(spc_shape_ref_params(t, SNES_TIMING_REF_BSNES)->timer_phase == -1 && spc_shape_ref_params(t, SNES_TIMING_REF_FPGA)->timer_phase == 1, "timer phase");
  CHECK(spc_shape_ref_params(t, SNES_TIMING_REF_BSNES)->stopped_cycles == 1, "stopped step");
  CHECK(db->count == 256 + nbranch && db->cls == QM_SHAPE_INSN && !strcmp(db->name, "spc700"), "descriptor fields (count %u)", db->count);

  /* 5. descriptor ops: lookup, length, edges */
  for (unsigned op = 0; op < 256; op++) {
    const SpcShape *s = db->lookup(db->table, op, SPC_X_TAKEN);
    CHECK(s && s == spc_shape_lookup(t, (uint8_t)op, SPC_X_TAKEN), "lookup %02X", op);
    unsigned n = 9; const QmEdge *e = db->edges(db->table, op, 0, &n);
    CHECK(e && n == 1 && e[0].offset == 0 && e[0].cut_mask == QM_ANY_EVENT && e[0].back == 0 && e[0].flags == QM_EDGE_MEMBER_END, "edges %02X", op);
    const uint32_t len = db->length(db->table, op, 0);
    CHECK(len == chip_to_master_floor(&spc_shape_ratio, t->shape[op][0].cycles), "length %02X", op);
  }
  CHECK(db->lookup(db->table, 256, 0) == NULL, "lookup out of range");
  const DeviceShapeSet *set = spc_shape_set(SNES_TIMING_REF_FPGA);
  CHECK(set->tables[QM_SHAPE_INSN] == df && !set->tables[QM_SHAPE_DMA] && !set->tables[QM_SHAPE_HALT] && set->ref == SNES_TIMING_REF_FPGA, "set");

  /* 6. mutations are caught (the checks above compare every field) */
  SpcShapeTable *m = malloc(sizeof *m); memcpy(m, t, sizeof *m);
  m->shape[0x8f][0].acc[1].cycle ^= 1;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) != db->hash, "access cycle mutation changes hash");
  memcpy(m, t, sizeof *m); m->shape[0x00][0].cycles++;
  CHECK(spc_shape_table_hash(m, SNES_TIMING_REF_BSNES) != db->hash, "cycle mutation changes hash");
  CHECK(!same_shape(&m->shape[0][0], &t->shape[0][0]), "same_shape sees a cycle change");
  free(m);

  /* 7. a rebuilt table is identical (deterministic) */
  SpcShapeTable *t2 = spc_shape_table_build();
  CHECK(t2 && !memcmp(t2->shape, t->shape, sizeof t->shape) && spc_shape_table_hash(t2, SNES_TIMING_REF_BSNES) == db->hash, "rebuild identical");
  spc_shape_table_free(t2);

  printf("spc shapes: %u checks, %u failures, hashes bsnes %#llx fpga %#llx\n", g_checks, g_fail, (unsigned long long)db->hash, (unsigned long long)df->hash);
  return g_fail != 0;
}
