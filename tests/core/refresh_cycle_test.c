#define _POSIX_C_SOURCE 200809L
/* Which S-CPU cycle a refresh belongs to (spec 6: execution model, per model; the refresh's length is the cost model's). What each reference does
 * (behavior only, nothing copied):
 *   bsnes    the refresh runs inside CPU::step() (sfc/cpu/timing.cpp:53-62), called from the access in progress: a read runs step<L-4>, the
 *            refresh check, the bus read, step<4>, the check again (memory.cpp read()); a write and an idle cycle step whole, then the check. So a
 *            refresh landing inside a cycle or at its end is part of THAT cycle: the access returns after it. lastCycle() (cpu/irq.cpp:89, the L
 *            macro) samples the interrupts before the last cycle's access: a refresh inside or at the end of the last cycle comes after the sample.
 *   mesence  the refresh fires in the 2-clock step of the access that reaches its point (SnesMemoryManager.cpp Exec/ProcessEvent, IncMasterClock40):
 *            part of that access; the interrupts are sampled at the start of the last cycle (SnesCpu.Shared.h:317-345): the same as bsnes.
 *   fpga     the refresh starts at a cycle boundary and is a stretch BEFORE the next cycle: "the stretched cycle (40 + 6) samples like any wait cycle
 *            at its end" (facts/wai-fpga-sim.md; facts/dma-fpga-sim.md: every halt starts at a cycle boundary, none mid-cycle): it belongs to the
 *            cycle after it.
 * Checked:
 *   sample   an LDA abs (four 8-clock cycles) with an IRQ or an NMI due at every clock around it and a refresh due at every clock of it, per pair
 *            (named and mixed: the execution model decides, the cost model gives the lengths) and per publication path (interpreter, compiled
 *            instruction, compiled block when the bridge accepts it). The rule, independent of the tables: the interrupt is taken at the LDA's end
 *            iff it would be without the refresh with its due time moved back by the refresh's length when the refresh lands at or before the
 *            last cycle's start, unchanged when it lands inside the last cycle (bsnes READ_PRE, mesence any 2-clock step) or at its end.
 *   trace    the reference trace (core_reftrace, the C record: one bus cycle, len from its start to its end, gap = halts between cycles): a run
 *            of one frame without DMA: under bsnes and mesence every refresh is inside a C record (len 46/48, no gap), under fpga it is a gap of
 *            40 before the next record; per pair.
 * Mixed pairs: which cycle a refresh belongs to is the EXECUTION model's (ShapeModel.in_cycle, read through the run's execution model, as the
 * reset entry): (mesence, fpga) counts it into the cycle, (fpga, bsnes) does not. Where it lands is still read from the pair's cost axis (the
 * cut rules, shape65.c Shape65Table.model; spec 6.6 moves them to the execution model in step (b)): the landing here is the cost model's. So
 * under (fpga, bsnes) a refresh at a read's L-4 lands inside the last cycle and, belonging to no cycle, moves the sample; and in the trace a
 * mid-cycle landing is inside its cycle's record whatever the execution model (the record runs from the cycle's start to its end), while a
 * refresh at a cycle end is inside the record only under an execution model that counts it so. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_bridge.h"
#include "core_run.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { REFRESH_LEN = 40 };
static const char *const k_models[3] = { "bsnes", "fpga", "mesence" };

/* ---- sample ---- */
typedef struct Rig { CoreSched s; CoreScpu c; CorePlainBus pb; CoreBus bus; CoreBridge br; } Rig;
/* native mode, M/X 8, I clear: LDA $1000; NOP x 4; both vectors point at an RTI */
static const uint8_t k_prog[] = { 0xad, 0x00, 0x10, 0xea, 0xea, 0xea, 0xea };
static void rig_init(Rig *r, const ShapeModel *bm, const ShapeModel *tm) {
  memset(r, 0, sizeof *r);
  core_plain_bus_init(&r->pb, &r->bus);
  memcpy(r->pb.mem + 0x8000, k_prog, sizeof k_prog);
  r->pb.mem[0xffee] = 0x00; r->pb.mem[0xffef] = 0x90; r->pb.mem[0xffea] = 0x00; r->pb.mem[0xffeb] = 0x90; r->pb.mem[0x9000] = 0x40;
  core_scpu_init_pair(&r->c, &r->bus, bm, tm);
  core_sched_init(&r->s); core_sched_add(&r->s, &r->c.part, &r->c.log);
  core_scpu_set_pc(&r->c, 0x8000); r->c.cpu->sp = 0x1ff; r->c.cpu->e = false; r->c.cpu->mf = true; r->c.cpu->xf = true; r->c.cpu->i = false;
  core_bridge_init(&r->br, &r->s, &r->s.member[0], &r->c);
}
static void rig_free(Rig *r) { core_scpu_free(&r->c); core_plain_bus_free(&r->pb); }
static unsigned pending_irqs(const CoreSched *s) { unsigned n = 0; for (unsigned i = 0; i < s->npend; i++) n += qm_is_interrupt_kind(qm_kind(&s->pend[i]->base)); return n; }

typedef struct Lda { uint32_t key; unsigned n; uint32_t addr[CORE_SCPU_MAX_CYCLES]; uint8_t type[CORE_SCPU_MAX_CYCLES], len[CORE_SCPU_MAX_CYCLES]; uint32_t nop_key; } Lda;

/* The execution model's landing (refresh_member_end_test.c's reference): the first point at or after `due` where the refresh may run. */
static uint64_t landing(const char *exec, const Lda *l, uint64_t due) {
  uint64_t t = 0;
  for (unsigned c = 0; c < l->n; c++) {
    const uint64_t s = t, e = t + l->len[c];
    if (!strcmp(exec, "mesence")) { for (uint64_t p = s + 2; p <= e; p += 2) if (p >= due) return p; }
    else {
      if (!strcmp(exec, "bsnes") && l->type[c] == CORE_ACC_READ && e - 4 > s && e - 4 >= due) return e - 4;
      if (e >= due) return e;
    }
    t = e;
  }
  return ~0ull;
}

/* One run: the interrupt (kind, due) and, if hdue >= 0, a refresh due at hdue, then the LDA by `path`; returns 1 if the interrupt was taken at its end. */
static int run_one(const ShapeModel *bm, const ShapeModel *tm, const Lda *l, int path, QmKind kind, uint64_t due, long hdue, int *refused) {
  Rig r; rig_init(&r, bm, tm);
  const uint64_t c0 = core_bridge_clock(&r.br);
  CoreInterruptEvent ev; core_scpu_irq_init(&ev, &r.c, kind, c0 + due, 1); core_sched_schedule(&r.s, &ev.irq.ev);
  CoreHaltEvent h;
  if (hdue >= 0) {
    core_halt_init(&h, QM_EVENT_HALT_REFRESH, &r.c.part, c0 + (uint64_t)hdue, 0, HALT_ROLE_REFRESH, 0);
    core_halt_lock_from_model(&h, tm); core_halt_in_cycle_from_model(&h, bm);   /* as the board: the lock from the cut rules' model (moves in step (b)), the cycle from the execution model */
    core_sched_schedule(&r.s, &h.h.ev);
  }
  *refused = 0;
  if (path == 0) core_scpu_step(&r.s, &r.s.member[0], &r.c);
  else if (path == 1) {
    const bool qi = r.c.cpu->irqWanted, qn = r.c.cpu->nmiWanted;   /* the compiled code's effect first, then the publication */
    interp816_runOpcode(r.c.cpu); r.c.cpu->irqWanted = qi; r.c.cpu->nmiWanted = qn;
    CHECK(core_bridge_publish_insn(&r.br, l->key, 0, l->addr, l->n) != 0);
  } else {
    QmBlockMember bm2[2] = { { l->key, 0x8000, 0 }, { l->nop_key, 0x8003, 0 } };
    QmBlockDef def = { QM_BLK_AOT_ROM, QM_BLKV_NONE, 0, bm2, 2 };
    QmBlockUnit blk; QmEdge edges[256];
    const uint64_t before = core_log_clock(&r.c.log);
    if (!core_bridge_publish_block(&r.br, &blk, &def, edges, 256)) { CHECK(core_log_clock(&r.c.log) == before); *refused = 1; rig_free(&r); return 0; }
    /* the block ends at the member that takes the interrupt: taken at the LDA's end iff it published the LDA alone */
    const int taken = blk.def->member_count == 1 && pending_irqs(&r.s) == 0;
    rig_free(&r); return taken;
  }
  const int taken = pending_irqs(&r.s) == 0;
  rig_free(&r);
  return taken;
}

static unsigned g_runs, g_moved, g_inside, g_refused, g_bad;
static void sample_pair(const char *exec, const char *cost) {
  const ShapeModel *bm = shape_model_find(exec), *tm = shape_model_find(cost);
  const char *rules = cost;   /* the cut rules' model (see the header) */
  Lda l; memset(&l, 0, sizeof l);
  { Rig a; rig_init(&a, bm, tm);
    core_scpu_step(&a.s, &a.s.member[0], &a.c);
    l.key = a.c.last_key; l.n = a.c.unit.ncyc;
    for (unsigned c = 0; c < l.n; c++) { l.addr[c] = a.c.unit.cyc[c].addr; l.type[c] = a.c.unit.cyc[c].type; l.len[c] = a.c.unit.cyc[c].len; }
    core_scpu_step(&a.s, &a.s.member[0], &a.c); l.nop_key = a.c.last_key;
    rig_free(&a); }
  uint64_t len = 0, last_start = 0;
  for (unsigned c = 0; c < l.n; c++) { last_start = len; len += l.len[c]; }
  CHECK(l.n == 4 && l.type[3] == CORE_ACC_READ);
  static const QmKind kinds[2] = { QM_EVENT_IRQ, QM_EVENT_NMI };
  for (int path = 0; path < 3; path++)
    for (unsigned ki = 0; ki < 2; ki++) {
      int taken0[200], refused;
      for (uint64_t due = 0; due < 200; due++) taken0[due] = run_one(bm, tm, &l, path, kinds[ki], due, -1, &refused);
      for (long hdue = 1; hdue <= (long)len; hdue++) {
        const uint64_t L = landing(rules, &l, (uint64_t)hdue);
        const int in_cycle = strcmp(exec, "fpga") != 0;   /* the execution model's: bsnes and mesence count it into the cycle it lands in */
        /* the sample point: the cut rules' (cost axis until step (b)): the last cycle's start + n; fpga: IRQ + 4, NMI - 1 (k_fpga_rules) */
        const long n = !strcmp(rules, "fpga") ? (kinds[ki] == QM_EVENT_IRQ ? 4 : -1) : 0;
        /* a refresh that belongs to a cycle moves the sample iff it ends that cycle at or before the sample point; one that is a stretch
         * before the next cycle (fpga) moves it whenever it lands inside the unit (at or before the last start, or, from the cost axis's rules,
         * inside the last cycle) */
        const int moves = in_cycle ? (long)L <= (long)last_start + n : L < len;
        for (uint64_t due = 0; due < 120; due++) {
          const int got = run_one(bm, tm, &l, path, kinds[ki], due, hdue, &refused);
          if (refused) { g_refused++; continue; }
          g_runs++;
          const int want = moves ? (due >= REFRESH_LEN ? taken0[due - REFRESH_LEN] : 1) : taken0[due];
          g_moved += moves; g_inside += !moves && L < len;
          if (got != want && g_bad++ < 12)
            fprintf(stderr, "  sample (%s, %s) %s %s: refresh due %ld lands at %llu (last cycle %llu..%llu), interrupt due %llu: %s, reference %s\n", exec, cost,
                    path == 0 ? "interp" : path == 1 ? "insn" : "block", qm_kind_name(kinds[ki]), hdue, (unsigned long long)L, (unsigned long long)last_start,
                    (unsigned long long)len, (unsigned long long)due, got ? "taken" : "not taken", want ? "taken" : "not taken");
        }
      }
    }
}

/* ---- trace ---- */
static uint8_t *rom_make(void) {
  uint8_t *rom = calloc(0x10000, 1);
  /* $8000: SEI; loop: LDA $1000; NOP; BRA loop */
  static const uint8_t code[] = { 0x78, 0xad, 0x00, 0x10, 0xea, 0x80, 0xfa };
  memcpy(rom, code, sizeof code);
  uint8_t *h = rom + 0x7fc0;
  memcpy(h, "CORE REFRESH CYCLE   ", 21);
  h[0x15] = 0x20; h[0x17] = 0x06; h[0x19] = 1;
  rom[0x7ffc] = 0x00; rom[0x7ffd] = 0x80;
  uint32_t sum = 0; for (unsigned i = 0; i < 0x10000; i++) sum += rom[i];
  h[0x1e] = (uint8_t)sum; h[0x1f] = (uint8_t)(sum >> 8); h[0x1c] = (uint8_t)~sum; h[0x1d] = (uint8_t)(~sum >> 8);
  return rom;
}
static void trace_pair(const uint8_t *rom, const char *exec, const char *cost, const char *dir) {
  char dig[600], str[600];
  snprintf(dig, sizeof dig, "%s/refresh_cycle.dig", dir); snprintf(str, sizeof str, "%s/refresh_cycle.stream", dir);
  setenv("SNESRECOMP_REF_TRACE", dig, 1); setenv("SNESRECOMP_REF_STREAM", str, 1); setenv("SNESRECOMP_REF_FROM", "1", 1); setenv("SNESRECOMP_REF_COUNT", "2", 1);
  setenv("SNESRECOMP_EXEC_MODEL", exec, 1); setenv("SNESRECOMP_COST_MODEL", cost, 1);
  CoreRunResult *r = calloc(1, sizeof *r);
  CoreRunOpts o = { .frames = 2 };
  CHECK(core_run_rom(rom, 0x10000, &o, r) == 1 && r->ok);
  unsetenv("SNESRECOMP_REF_TRACE"); unsetenv("SNESRECOMP_REF_STREAM"); unsetenv("SNESRECOMP_REF_FROM"); unsetenv("SNESRECOMP_REF_COUNT");
  unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL");
  FILE *f = fopen(str, "r");
  CHECK(f != NULL);
  unsigned recs = 0, gaps40 = 0, gaps_other = 0, long_recs = 0, bad_len = 0; char ln[200];
  while (f && fgets(ln, sizeof ln, f)) {
    char k; unsigned a; unsigned long long len, gap;
    if (ln[0] != 'C' || sscanf(ln, "C %c %x %llu %llu", &k, &a, &len, &gap) != 4) continue;
    recs++;
    if (gap == REFRESH_LEN) gaps40++; else if (gap) gaps_other++;
    if (len >= REFRESH_LEN) { long_recs++; if (len != REFRESH_LEN + 6 && len != REFRESH_LEN + 8) bad_len++; }
  }
  if (f) fclose(f);
  const int inside = strcmp(exec, "fpga") != 0;   /* the execution model's (see the header) */
  printf("  [trace (%s, %s)] %u C records: %u with a refresh inside, %u gaps of %u, %u other gaps\n", exec, cost, recs, long_recs, gaps40, REFRESH_LEN, gaps_other);
  CHECK(recs > 1000 && gaps_other == 0 && bad_len == 0);
  if (inside) CHECK(gaps40 == 0 && long_recs > 200);
  else if (!strcmp(cost, "fpga")) CHECK(long_recs == 0 && gaps40 > 200);
  else CHECK(gaps40 > 0 && long_recs + gaps40 > 200);   /* end landings are gaps; the cost axis's mid-cycle landings are inside (see the header) */
  free(r); remove(dig); remove(str);
}

int main(void) {
  unsetenv("SNESRECOMP_TIMING_REF"); unsetenv("SNESRECOMP_EXEC_MODEL"); unsetenv("SNESRECOMP_COST_MODEL");
  shape_models_register_builtins();
  for (unsigned b = 0; b < 3; b++) for (unsigned t = 0; t < 3; t++) sample_pair(k_models[b], k_models[t]);
  printf("refresh cycle: sample: %u runs (%u with the refresh before the last cycle, %u inside it), %u refused blocks, %u mismatches\n", g_runs, g_moved, g_inside, g_refused, g_bad);
  CHECK(g_bad == 0 && g_moved > 0 && g_inside > 0);
  uint8_t *rom = rom_make();
  const char *tmp = getenv("TMPDIR");
  for (unsigned b = 0; b < 3; b++) for (unsigned t = 0; t < 3; t++) trace_pair(rom, k_models[b], k_models[t], tmp && *tmp ? tmp : "/tmp");
  free(rom);
  if (g_fail) { fprintf(stderr, "core refresh cycle: %d failures\n", g_fail); return 1; }
  printf("core refresh cycle: ok\n");
  return 0;
}
