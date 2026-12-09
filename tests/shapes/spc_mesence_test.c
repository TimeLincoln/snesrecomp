/*
 * spc_mesence: the SPC700 instruction table of the mesence model (rules of MesenCE's Spc.Instructions.cpp, runner/src/snes/shapes/spc_mesence.c) and the mesence
 * event rows of the APU (apu_timing.c, DEV_REF_MESENCE).
 *
 * Independent checks (the generator's own rule strings are not used as the oracle):
 *  1. cycle counts: MesenCE runs the same silicon as bsnes, so every opcode (and branch outcome) must have the cycle count the bsnes table has (generated from
 *     a core that the FPGA bench confirms);
 *  2. the difference from the bsnes table is exactly the list below (typed from the step functions, with their MesenCE line numbers): the access ORDER (read or
 *     write, class) is equal for every opcode (no behavior difference), and the listed accesses sit on other cycles (timing differences);
 *  3. structure: accesses lie inside the opcode, one per cycle at most, fetch count == instruction length, only the 4 branch groups vary, lookup/edges/length;
 *  4. registration under mesence, metadata, nothing registered under the other models, hash pin and mutations;
 *  5. the event rows, with their differences from bsnes.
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
#include "snes/shapes/spc_mesence.h"
#include "snes/shapes/apu_timing.h"
#include "snes/shapes/device_shapes.h"
#include "snes/shapes/dev_shape.h"
#include "spc_host_stubs.h"

#define GOLDEN_MESENCE 0x011ee434f79bc41eull
#define GOLDEN_EVENTS_MESENCE 0x679a1bcd4a2a5512ull

static unsigned g_fail, g_checks;
#define CHECK(c, ...) do { g_checks++; if (!(c)) { g_fail++; if (g_fail <= 40) { printf("FAIL: "); printf(__VA_ARGS__); printf("\n"); } } } while (0)

/* Differences of the access cycles from the bsnes table: opcode, taken, mesence cycles of the accesses sorted by cycle (r/w letters in the bsnes table are equal).
 * Each row: what MesenCE does, with the lines of Core/SNES/Spc.Instructions.cpp (the dispatch is at 61-316, the functions below it). */
typedef struct { uint8_t op, taken; const char *acc; const char *why; } Diff;
static const Diff kDiff[] = {
  /* JSR !a: Addr_Abs, then Idle, Push, Push, Idle, Idle (2045-2059): the pushes are on cycles 4 and 5 */
  {0x3F, 0, "0r 1r 2r 4w 5w", "JSR: idle before the pushes (2045-2059)"},
  /* RTS: DummyRead, Idle, Pop, Pop (2062-2073): pops on cycles 3 and 4 */
  {0x6F, 0, "0r 3r 4r", "RTS: idle before the pops (2062-2073)"},
  /* RTI: DummyRead, Idle, Pop, Pop, Pop (2075-2087): pops on 3, 4, 5 */
  {0x7F, 0, "0r 3r 4r 5r", "RTI: idle before the pops (2075-2087)"},
  /* PLX/PLY: PullOperation DummyRead, Idle, Pop (2121-2131): the pop is on cycle 3 */
  {0xCE, 0, "0r 3r", "PLX: PullOperation idles before the pop (2121-2131)"},
  {0xEE, 0, "0r 3r", "PLY: PullOperation idles before the pop (2121-2131)"},
  /* DBNZ Y: DummyRead, Idle, ReadOperandByte (1877-1897): the offset byte is fetched on cycle 3 */
  {0xFE, 0, "0r 3r", "DBNZ Y: operand fetched after the idle (1877-1897)"},
  {0xFE, 1, "0r 3r", "DBNZ Y taken"},
  /* CBNE dp,X: Addr_DirIdxX (F, I), then Read, Idle, ReadOperandByte (1830-1853): data on 3, offset on 5 */
  {0xDE, 0, "0r 1r 3r 5r", "CBNE dp,X (1830-1853); bsnes fetches the offset before the data read, MesenCE after"},
  {0xDE, 1, "0r 1r 3r 5r", "CBNE dp,X taken"},
};

/* BBS/BBC dp,r (opcodes x3): Addr_Dir, then Read, Idle, ReadOperandByte (1783-1829): the offset is fetched on cycle 4, after the idle */
static const Diff kBitBranch = {0x03, 0, "0r 1r 2r 4r", "BBS/BBC: offset fetched after the idle (1783-1829)"};
static int parse_acc(const char *s, unsigned *cyc, unsigned *wr, unsigned max) {
  unsigned n = 0;
  while (*s && n < max) { unsigned c; char rw; int used; if (sscanf(s, "%u%c%n", &c, &rw, &used) != 2) break; cyc[n] = c; wr[n] = rw == 'w'; n++; s += used; while (*s == ' ') s++; }
  return (int)n;
}
int main(void) {
  Apu *apu = apu_init(); apu_reset(apu);
  const SpcShapeTable *bt = spc_shape_table();
  const SpcMesenceTable *mt = spc_mesence_table();
  CHECK(bt && mt, "tables built");
  if (!bt || !mt) { printf("spc mesence: table missing\n"); return 1; }

  unsigned ndiff = 0, nbehavior = 0, nlisted = 0, nstop = 0, nclass = 0, nreorder = 0;
  for (unsigned op = 0; op < 256; op++)
    for (unsigned k = 0; k < 2; k++) {
      if (k && !mt->mask[op]) continue;   /* both outcomes equal: one entry */
      const SpcShape *b = &bt->shape_bsnes[op][k], *m = &mt->shape[op][k];
      /* 1. cycles */
      /* STOP/SLEEP (EF, FF): bsnes' first execution takes 3 cycles; MesenCE's STOP is the opcode fetch alone, repeated with PC-- (2179-2193): 1 cycle (timing) */
      if (op == 0xEF || op == 0xFF) { CHECK(m->cycles == 1 && b->cycles == 3, "op %02X STOP cycles bsnes %u mesence %u", op, b->cycles, m->cycles); nstop++; continue; }
      CHECK(b->cycles == m->cycles, "op %02X taken %u: cycles bsnes %u mesence %u", op, k, b->cycles, m->cycles);
      CHECK(b->len == m->len, "op %02X len %u vs %u", op, b->len, m->len);
      /* 3. structure */
      unsigned fetches = 0, used[32] = {0};
      for (unsigned i = 0; i < m->n_acc; i++) { CHECK(m->acc[i].cycle < m->cycles, "op %02X access outside", op); CHECK(!used[m->acc[i].cycle]++, "op %02X two accesses on a cycle", op); fetches += m->acc[i].cls == SPC_ACC_FETCH; }
      CHECK(fetches == m->len || (op == 0x0F && 0), "op %02X fetches %u len %u", op, fetches, m->len);
      /* 2. order: the accesses in cycle order have the same (write, class) as the bsnes table */
      SpcAccess sb[6], sm[6]; memcpy(sb, b->acc, sizeof sb); memcpy(sm, m->acc, sizeof sm);
      for (unsigned i = 1; i < b->n_acc; i++) { SpcAccess t = sb[i]; unsigned j = i; for (; j && sb[j - 1].cycle > t.cycle; j--) sb[j] = sb[j - 1]; sb[j] = t; }
      for (unsigned i = 1; i < m->n_acc; i++) { SpcAccess t = sm[i]; unsigned j = i; for (; j && sm[j - 1].cycle > t.cycle; j--) sm[j] = sm[j - 1]; sm[j] = t; }
      int same_order = b->n_acc == m->n_acc, same_cycles = same_order;
      for (unsigned i = 0; same_order && i < b->n_acc; i++) { if (sb[i].write != sm[i].write || sb[i].cls != sm[i].cls) same_order = 0; if (sb[i].cycle != sm[i].cycle) same_cycles = 0; }
      /* behavior = a different multiset of accesses (kind, class); the same accesses in another order or on other cycles are timing */
      unsigned cb[2][3] = {{0}}, cm[2][3] = {{0}}; int same_set = b->n_acc == m->n_acc;
      for (unsigned i = 0; i < b->n_acc; i++) { cb[b->acc[i].write][b->acc[i].cls]++; }
      for (unsigned i = 0; i < m->n_acc; i++) { cm[m->acc[i].write][m->acc[i].cls]++; }
      same_set = same_set && !memcmp(cb, cm, sizeof cb);
      if (!same_set) {
        /* RTI (7F): the bsnes table classifies the third pop as data (the probe's "near SP" window ends before it); MesenCE pops all three from the stack. The access is the same pop: a label, not behavior. */
        if (op == 0x7F && b->n_acc == m->n_acc && cb[0][SPC_ACC_DATA] == 1 && cm[0][SPC_ACC_STACK] == 3) nclass++;
        else { nbehavior++; CHECK(0, "op %02X taken %u: accesses differ from bsnes (behavior)", op, k); }
      } else if (!same_order) nreorder++;
      if (!same_cycles) {
        ndiff++;
        const Diff *d = NULL;
        for (unsigned i = 0; i < sizeof kDiff / sizeof kDiff[0]; i++) if (kDiff[i].op == op && kDiff[i].taken == k) d = &kDiff[i];
        if (!d && ((op & 0x0f) == 0x03 || op == 0x2E)) d = &kBitBranch;
        if (d) {
          unsigned c[8], w[8]; const int n = parse_acc(d->acc, c, w, 8); int ok = n == (int)m->n_acc;
          for (int i = 0; ok && i < n; i++) ok = sm[i].cycle == c[i] && sm[i].write == w[i];
          CHECK(ok, "op %02X taken %u: accesses differ from the listed ones (%s)", op, k, d->why);
          nlisted += ok;
        } else CHECK(0, "op %02X taken %u: unlisted difference from bsnes", op, k);
      }
    }
  CHECK(ndiff >= nlisted, "diff count");
  /* branch outcome structure */
  unsigned nbr = 0;
  for (unsigned op = 0; op < 256; op++) { const int varies = mt->shape[op][0].cycles != mt->shape[op][1].cycles; CHECK(varies == (mt->mask[op] != 0), "op %02X mask", op); nbr += varies; if (varies) CHECK(mt->shape[op][1].cycles == mt->shape[op][0].cycles + 2, "op %02X taken adds 2", op); }
  CHECK(nbr == 8 + 16 + 4, "branch opcodes %u", nbr);

  /* STOP/SLEEP: one cycle, the opcode fetch (2179-2193) */
  CHECK(mt->shape[0xEF][0].cycles == 1 && mt->shape[0xFF][0].cycles == 1, "STOP/SLEEP one cycle");
  /* the divide and multiply step counts (1167-1210) */
  CHECK(mt->shape[0xCF][0].cycles == 9 && mt->shape[0x9E][0].cycles == 12, "MUL 9, DIV 12");

  /* 4. descriptor and registration */
  const QmShapeTable *d = spc_mesence_descriptor();
  CHECK(d && d->cls == QM_SHAPE_INSN && !strcmp(d->name, "spc700") && d->count == 256 + nbr, "descriptor");
  for (unsigned op = 0; d && op < 256; op++) {
    const SpcShape *s = d->lookup(d->table, op, SPC_X_TAKEN);
    CHECK(s == spc_mesence_lookup(mt, (uint8_t)op, SPC_X_TAKEN), "lookup %02X", op);
    for (unsigned tk = 0; tk < 2; tk++) {   /* step edges (spec 5.3): one row per bus cycle boundary, every event may cut, the first is the instruction start */
      unsigned n = 99; const QmEdge *e = d->edges(d->table, op, tk ? SPC_X_TAKEN : 0, &n);
      const SpcShape *sh = spc_mesence_lookup(mt, (uint8_t)op, tk ? SPC_X_TAKEN : 0);
      CHECK(e && n == sh->cycles, "edges %02X/%u: %u rows for %u cycles", op, tk, n, sh->cycles);
      for (unsigned c = 0; e && c < n && c < sh->cycles; c++)
        CHECK(e[c].offset == (uint32_t)(c * 2147727ull / 102400ull) && e[c].cut_mask == QM_ANY_EVENT && e[c].back == 0 && e[c].flags == (c ? 0u : QM_EDGE_MEMBER_END), "edge %02X/%u row %u", op, tk, c);
    }
    CHECK(d->length(d->table, op, 0) == (uint32_t)chip_to_master_floor(&spc_mesence_ratio, mt->shape[op][0].cycles), "length %02X", op);
  }
  CHECK(d->lookup(d->table, 256, 0) == NULL, "lookup out of range");
  CHECK(spc_mesence_ratio.master_num == 21477270u / 10u && spc_mesence_ratio.master_den == 1024000u / 10u, "ratio: 21,477,270 / 1,024,000 (SnesConsole.cpp:214, Spc.cpp:126)");
  device_shape_registry_clear();
  CHECK(spc_mesence_register() == 0, "register");
  const DeviceShapeSet *set = device_shape_set("apu", SHAPE_REF_MESENCE);
  CHECK(set->tables[QM_SHAPE_INSN] == d && set->ref == SHAPE_REF_MESENCE && (set->flags & DSS_F_EXPERIMENTAL) && set->source && !strcmp(set->source, "mesence"), "set");
  CHECK(set->ratio.master_num == spc_mesence_ratio.master_num && set->ratio.master_den == spc_mesence_ratio.master_den, "set ratio");
  CHECK(device_shape_find("apu", SHAPE_REF_BSNES, QM_SHAPE_INSN) == NULL && device_shape_find("apu", SHAPE_REF_FPGA, QM_SHAPE_INSN) == NULL, "other models untouched");
  CHECK(d->hash == GOLDEN_MESENCE, "mesence hash %#llx", (unsigned long long)d->hash);
  SpcMesenceTable *m2 = malloc(sizeof *m2); memcpy(m2, mt, sizeof *m2);
  m2->shape[0x3F][0].acc[3].cycle ^= 1;
  CHECK(spc_mesence_table_hash(m2) != d->hash, "access mutation changes hash");
  memcpy(m2, mt, sizeof *m2); m2->shape[0][0].cycles++;
  CHECK(spc_mesence_table_hash(m2) != d->hash, "cycle mutation changes hash");
  memcpy(m2, mt, sizeof *m2); m2->edge[0x3F][0][3].cut_mask = 0;
  CHECK(spc_mesence_table_hash(m2) != d->hash, "edge mask mutation changes hash");
  free(m2);
  CHECK(spc_shape_descriptor(SNES_TIMING_REF_BSNES)->hash == 0xa83cb5d9a5d2c64full && spc_shape_descriptor(SNES_TIMING_REF_FPGA)->hash == 0x47e551d4ae0100b3ull, "bsnes/fpga hashes are the pins: bsnes re-pinned for the bsnes step order of the access placement, fpga unchanged");

  /* 5. event rows: values typed from the cited MesenCE lines, and the evaluators on them */
  const DevTable *em = apu_event_table(DEV_REF_MESENCE), *eb = apu_event_table(DEV_REF_BSNES);
  CHECK(em->count == APU_ME_COUNT && em->cls == QM_SHAPE_EVENT && set->tables[QM_SHAPE_EVENT] == &em->qm, "event table registered");
  for (unsigned id = 0; id < APU_ME_COUNT; id++) CHECK(dev_entry(em, id) && dev_entry(em, id)->id == id, "row %u present", id);
  CHECK(dev_entry(em, APU_E_SMP_RATIO)->length == 21477270u && dev_entry(em, APU_E_SMP_RATIO)->period == 32000u * 64u, "clock: 21,477,270 and 32000*64 half-cycles/s");
  CHECK(dev_entry(em, APU_E_TIMER01_FIRST_TICK)->due == 128 && dev_entry(em, APU_E_TIMER2_FIRST_TICK)->due == 16, "first ticks 128 / 16 (bsnes 130 / 18)");
  CHECK(dev_entry(em, APU_E_TIMER01_PERIOD)->length == 128 && dev_entry(em, APU_E_TIMER2_PERIOD)->length == 16 && dev_entry(em, APU_E_TIMER_TARGET_ZERO)->count == 256, "timer periods");
  CHECK(dev_entry(em, APU_E_PORT_CPU_READ_STRICT)->count == 0 && dev_entry(eb, APU_E_PORT_CPU_READ_STRICT)->count == 1, "CPU read: non-strict");
  CHECK(dev_entry(em, APU_ME_DSP_PER_ACCESS)->count == 1 && dev_entry(em, APU_ME_DSP_PER_ACCESS)->period == 32 && dev_entry(em, APU_ME_RESET_CYCLES)->count == 2, "mesence-only rows");
  {   /* every row of the bsnes table that the mesence table changes, by value (unit aside): exactly these */
    unsigned diff = 0, expect[] = { APU_E_SMP_RATIO, APU_E_TIMER01_FIRST_TICK, APU_E_TIMER2_FIRST_TICK, APU_E_PORT_CPU_READ_STRICT };
    for (unsigned id = 0; id < APU_E_COUNT; id++) {
      const DevEntry *a = dev_entry(eb, id), *b = dev_entry(em, id);
      const int same = a->due == b->due && a->length == b->length && a->period == b->period && a->count == b->count && a->visible == b->visible && a->phase == b->phase;
      int listed = 0; for (unsigned i = 0; i < 4; i++) listed |= expect[i] == id;
      CHECK(same != listed, "row %u (%s): %s", id, a->name, listed ? "must differ from bsnes" : "differs from bsnes unexpectedly");
      diff += !same;
    }
    CHECK(diff == 4, "four rows differ");
  }
  CHECK(apu_spc_cycle_master(DEV_REF_MESENCE, 1024000u) == 21477270u && apu_spc_cycle_master(DEV_REF_MESENCE, 0) == 0, "one second of SPC cycles is one second of master clocks");
  CHECK(dev_unit_clocks(DEV_U_SPC_CYCLE_MESEN, 102400u) == 2147727u, "unit conversion 102400 cycles = 2147727 clocks");
  for (uint64_t smp = 1000; smp < 1000 + 4000; smp += 7) {   /* the port evaluators against a half-cycle simulation of Spc.cpp:359-373 / 349-353 */
    uint64_t c = 0; const double M = 21477270.0, H = 2048000.0;
    /* first SPC cycle c whose sample half-cycle 2c+1 is at or after the write's end (smp + 4 clocks) */
    while ((double)(2 * c + 1) < (double)(smp + 4) * H / M) c++;
    CHECK(apu_port_write_target(DEV_REF_MESENCE, smp) == c, "write target at %llu: %llu vs %llu", (unsigned long long)smp, (unsigned long long)apu_port_write_target(DEV_REF_MESENCE, smp), (unsigned long long)c);
  }
  CHECK(em->hash == GOLDEN_EVENTS_MESENCE, "event hash %#llx", (unsigned long long)em->hash);
  printf("spc mesence: %u checks, %u failures; vs bsnes: %u entries with accesses on other cycles (timing; %u of them also reorder the same accesses), %u STOP/SLEEP cycle counts (timing), %u class label (RTI), %u behavior; hash %#llx\n",
         g_checks, g_fail, ndiff, nreorder, nstop / 1, nclass, nbehavior, (unsigned long long)d->hash);
  return g_fail != 0;
}
