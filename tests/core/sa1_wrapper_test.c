#define _POSIX_C_SOURCE 200809L
/* The SA-1 participant (core/core_sa1.c) on a synthetic SA-1 (sa1_create, no game data) and a hand-made S-CPU log, per (behavior, timing) pair:
 *   - every SA-1 cycle's length against an independent model of the timing model's reference, written here from the references' rules (not
 *     from bus_timing.c): bsnes sa1/memory.cpp (steps, conflict tests on the S-CPU's last address), MesenCE Sa1Cpu.cpp ProcessCpuCycle (the
 *     previous access's class against the sampled S-CPU class), MiSTer SA1.vhd as measured (ROM / BW-RAM held from 4 clocks into an S-CPU
 *     cycle, I-RAM from 3, BW-RAM 2 free clocks in a row); and the jump cost of the behavior model (bsnes idleJump, MesenCE IdleEndJump; fpga none);
 *   - with the S-CPU on WRAM, ROM, I-RAM and BW-RAM;
 *   - catch_up(T): whole instructions, never past T nor the S-CPU's published frontier (spec 4.6);
 *   - the sequential DMA: the CPU stalls; one unit per byte, each the timing model's slot (sa1_dma_shapes, read here as data) with the S-CPU on WRAM;
 *   - save/load in the middle of an exchange: the state saved after a catch-up, the run continued, the state loaded and the same run made again:
 *     the same SA-1 log;
 *   - an S-CPU write takes effect at its own clock (the link's TO_CHIP entry): written in the middle of an S-CPU instruction (after the S-CPU's
 *     published frontier), the SA-1's reads before that clock see the old value and the first read at or after it the new one; the release from
 *     reset ($2200) likewise: the SA-1's first instruction starts at the write's clock, not where the held SA-1 stood. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core_sa1.h"
#include "core_log.h"
#include "snes/sa1_dev.h"
#include "snes/interp816.h"
#include "snes/shape_model.h"
#include "snes/saveload.h"

int interp816_opcode_hook(uint32_t addr) { (void)addr; return 0; }
void RtlApuLock(void) {}
void RtlApuUnlock(void) {}
static int g_fail;
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); g_fail++; } } while (0)

enum { ROM_SIZE = 0x10000, BW_SIZE = 0x2000, ORG = 0x8000 };
enum { M_OTHER, M_ROM, M_BW, M_IRAM };
static int is_rom(uint32_t a) { return (a & 0x408000u) == 0x008000u || (a & 0xc00000u) == 0xc00000u; }
static int is_bw(uint32_t a) { return (a & 0x40e000u) == 0x006000u || (a & 0xe00000u) == 0x400000u || (a & 0xf00000u) == 0x600000u; }
static unsigned sa1_class(uint32_t a, int mesence) {
  if (is_rom(a)) return M_ROM;
  if (is_bw(a)) return M_BW;
  const uint32_t m = mesence ? 0x40f000u : 0x40f800u;
  if ((a & m) == 0 || (a & m) == 0x3000u) return M_IRAM;
  return M_OTHER;
}
static unsigned cpu_class(uint32_t a) {   /* the S-CPU's view (bsnes rom.cpp/bwram.cpp/iram.cpp conflict regions) */
  if (is_rom(a)) return M_ROM;
  if ((a & 0x40e000u) == 0x006000u || (a & 0xf00000u) == 0x400000u) return M_BW;
  if ((a & 0x40f800u) == 0x003000u) return M_IRAM;
  return M_OTHER;
}

/* the SA-1 program at $00:8000 (emulation mode, 8-bit): the access classes in turn, and a jump back into ROM */
static uint8_t *make_rom(void) {
  uint8_t *rom = calloc(ROM_SIZE, 1);
  static const uint8_t prog[] = {
    0xad, 0x00, 0x30,   /* LDA $3000   I-RAM */
    0xad, 0x00, 0x60,   /* LDA $6000   BW-RAM */
    0x8d, 0x10, 0x00,   /* STA $0010   I-RAM */
    0xea,               /* NOP         internal */
    0xad, 0x00, 0x81,   /* LDA $8100   ROM */
    0xad, 0x00, 0x22,   /* LDA $2200   (a register: other; $2200 reads open bus) */
    0x4c, 0x00, 0x80,   /* JMP $8000   a jump into ROM */
  };
  memcpy(rom, prog, sizeof prog);
  /* $8100: the DMA program (normal DMA ROM $9000 -> I-RAM $0100, 16 bytes), then a loop */
  static const uint8_t dma[] = {
    0xa9, 0x80, 0x8d, 0x30, 0x22,                                   /* LDA #$80 STA $2230: enable, ROM -> I-RAM */
    0xa9, 0x00, 0x8d, 0x32, 0x22, 0xa9, 0x90, 0x8d, 0x33, 0x22, 0xa9, 0x00, 0x8d, 0x34, 0x22,   /* source $00:9000 */
    0xa9, 0x10, 0x8d, 0x38, 0x22, 0xa9, 0x00, 0x8d, 0x39, 0x22,     /* 16 bytes */
    0xa9, 0x00, 0x8d, 0x35, 0x22, 0xa9, 0x01, 0x8d, 0x36, 0x22,     /* destination $0100: the high byte starts it */
    0xea, 0x80, 0xfd,                                               /* NOP; BRA to the NOP */
  };
  memcpy(rom + 0x0200, dma, sizeof dma);
  /* $8300: poll a flag in I-RAM the S-CPU writes, then a loop */
  static const uint8_t poll[] = {
    0xad, 0x00, 0x30,   /* LDA $3000 */
    0xf0, 0xfb,         /* BEQ back to the LDA */
    0x8d, 0x02, 0x30,   /* STA $3002 */
    0x80, 0xfe,         /* BRA to itself */
  };
  memcpy(rom + 0x0300, poll, sizeof poll);
  /* $8400: CLI, then a loop (the SA-1 takes an IRQ); $8420: the IRQ handler, a loop (ROM: the interrupt's target is in ROM) */
  static const uint8_t irq[] = { 0x58, 0x80, 0xfe };
  memcpy(rom + 0x0400, irq, sizeof irq);
  rom[0x0420] = 0x80; rom[0x0421] = 0xfe;
  for (unsigned i = 0; i < 16; i++) rom[0x1000 + i] = (uint8_t)(i * 13 + 7);
  return rom;
}

/* the S-CPU's log: back-to-back read cycles of `len` clocks at `addr`, up to `to` */
static void cpu_cycles(CoreLog *l, uint32_t addr, unsigned len, uint64_t to) {
  while (core_log_frontier(l) + len <= to) {
    const QmEntry e = { core_log_frontier(l), len, 0, 0, addr, QM_UNIT_INSN, QM_PART_SCPU, CORE_ACC_READ };
    core_log_append(l, &e);
  }
}

typedef struct Rig { uint8_t *rom, *bw; Sa1 *sa1; CoreLog cpu; CoreSa1 *w; CoreCursor out; } Rig;
static void rig_init(Rig *r, const char *model, uint16_t start) {
  memset(r, 0, sizeof *r);
  r->rom = make_rom(); r->bw = calloc(BW_SIZE, 1);
  r->sa1 = sa1_create(r->rom, ROM_SIZE, r->bw, BW_SIZE);
  sa1_reset(r->sa1);
  core_log_init(&r->cpu, 0);
  r->w = calloc(1, sizeof *r->w);
  CHECK(core_sa1_init(r->w, r->sa1, &r->cpu, shape_model_find(model)));
  core_cursor_attach(&r->out, &r->w->log);
  /* the S-CPU sets the SA-1's reset vector and releases it at 40 */
  core_sa1_cpu_write(r->w, 0x002203, (uint8_t)start, 0);
  core_sa1_cpu_write(r->w, 0x002204, (uint8_t)(start >> 8), 0);
  core_sa1_cpu_write(r->w, 0x002226, 0x80, 0);   /* S-CPU BW-RAM writes */
  core_sa1_cpu_write(r->w, 0x002229, 0xff, 0);
  core_sa1_cpu_write(r->w, 0x002200, 0x00, 40);
}
static void rig_free(Rig *r) {
  core_cursor_detach(&r->out);
  core_sa1_free(r->w); free(r->w);
  sa1_destroy(r->sa1); core_log_free(&r->cpu); free(r->rom); free(r->bw);
}

/* ---- the independent models ---- */
typedef struct Ref {
  int model;          /* 0 bsnes, 1 fpga, 2 mesence (timing) */
  int beh;            /* 0 bsnes, 1 fpga, 2 mesence (behavior) */
  uint32_t cpu_addr; unsigned cpu_len;   /* the S-CPU's uniform cycles (from 0) */
  unsigned prev;      /* mesence: the previous SA-1 access's class */
} Ref;
/* fpga: is `mem` free over [t, t+2) (S-CPU cycles [k*len, (k+1)*len) hold from 4 (ROM, BW-RAM) or 3 (I-RAM) clocks in) */
static int fpga_free(const Ref *r, unsigned mem, uint64_t t) {
  if (cpu_class(r->cpu_addr) != mem) return 1;
  for (uint64_t s = (t / r->cpu_len) * r->cpu_len; s < t + 2; s += r->cpu_len) {
    const uint64_t from = s + (r->cpu_len <= 4 ? 0 : mem == M_IRAM ? 3 : 4), end = s + r->cpu_len;
    if (from < t + 2 && t < end) return 0;
  }
  return 1;
}
/* SA-1 clocks of one cycle (type: CORE_ACC_*) at master clock t */
static unsigned ref_cycle(Ref *r, unsigned type, uint32_t addr, uint64_t t) {
  const int mes = r->model == 2;
  const unsigned mem = type == CORE_ACC_IDLE ? M_OTHER : sa1_class(addr, mes), cpu = cpu_class(r->cpu_addr);
  switch (r->model) {
    case 0: {   /* bsnes memory.cpp:10-58 */
      if (type == CORE_ACC_IDLE) return 1;
      static const unsigned base[4] = { 1, 1, 2, 1 }, tests[4] = { 0, 1, 2, 2 };
      unsigned c = base[mem];
      for (unsigned i = 0; i < tests[mem]; i++) if (cpu == mem) c++;   /* uniform S-CPU cycles: the last address is always cpu_addr */
      return c;
    }
    case 2: {   /* ProcessCpuCycle */
      if (type == CORE_ACC_IDLE) return 1;
      const unsigned prev = r->prev;
      unsigned c = 1;
      const int conflict = cpu == prev && prev != M_OTHER;
      if (prev == M_BW) { c += 1; if (conflict) c += 2; }
      else if (conflict) { c += 1; if (prev == M_IRAM && r->cpu_len == 6) c += 1; }
      r->prev = mem;
      return c;
    }
    default: {   /* fpga */
      if (type == CORE_ACC_IDLE || mem == M_OTHER) return 1;
      const unsigned run = mem == M_BW ? 2 : 1;
      uint64_t s = t;
      for (;;) { unsigned i = 0; while (i < run && fpga_free(r, mem, s + 2 * i)) i++; if (i == run) break; s += 2 * (i + 1); }
      return (unsigned)((s - t) / 2) + (mem == M_BW ? 2 : 1);
    }
  }
}
static unsigned ref_jump(const Ref *r, uint32_t target) {   /* JMP into ROM: bsnes idleJump / MesenCE IdleEndJump; fpga none */
  if (r->beh == 1 || !is_rom(target)) return 0;
  return 1 + (cpu_class(r->cpu_addr) == M_ROM);
}

/* run the program with the S-CPU on `cpu_addr` cycles of `len`; check every cycle of every instruction */
static void test_costs(const char *model, int mi, uint32_t cpu_addr, unsigned len) {
  Rig r; rig_init(&r, model, ORG);
  cpu_cycles(&r.cpu, cpu_addr, len, 20000);
  core_sa1_catch_up(r.w, 18000);
  CHECK(core_sa1_clock(r.w) <= 18000);
  Ref ref = { mi, mi, cpu_addr, len, M_OTHER };
  QmEntry e;
  unsigned insns = 0, cycles = 0, bad = 0, jumps = 0;
  uint64_t t_end = 0;
  int started = 0;
  /* each instruction's pieces: one per cycle (nothing cuts them here) */
  QmEntry piece[32]; unsigned np = 0;
  for (int more = 1; more;) {
    more = core_cursor_next(&r.out, &e);
    if (more && e.kind == QM_UNIT_INSN && e.unit_offset != 0) { if (np < 32) piece[np++] = e; continue; }
    if (np) {   /* an instruction ended */
      const uint32_t pc = piece[0].arg;
      const uint8_t op = r.rom[pc & 0x7fff];
      if (started) {
        for (unsigned i = 0; i < np; i++) {
          unsigned want = ref_cycle(&ref, piece[i].reserved, piece[i].arg, piece[i].start);
          if (i == np - 1 && op == 0x4c) { want += ref_jump(&ref, ORG); jumps++; }
          if (piece[i].length != 2ull * want) {
            if (bad++ < 6) fprintf(stderr, "  [%s] S-CPU %06x/%u: insn %06x cycle %u (%06x type %u) at %llu: %llu clocks, want %u\n", model, cpu_addr, len, pc, i,
                                   piece[i].arg, piece[i].reserved, (unsigned long long)piece[i].start, (unsigned long long)piece[i].length, 2 * want);
          }
          cycles++;
        }
        insns++;
      } else if (op == 0x4c) started = 1;   /* the first lap starts after the first JMP (the mesence previous class is then known: the JMP's last read) */
      if (op == 0x4c) ref.prev = M_ROM;
      t_end = piece[np - 1].start + piece[np - 1].length;
      np = 0;
    }
    if (more && e.kind == QM_UNIT_INSN) piece[np++] = e;
  }
  CHECK(bad == 0 && insns > 100 && jumps > 10);
  CHECK(t_end == core_sa1_clock(r.w));
  printf("  [behavior %s, timing %s] S-CPU on %06x (%u clocks): %u instructions, %u cycles, %u jumps, as the reference\n", model, model, cpu_addr, len, insns, cycles, jumps);
  rig_free(&r);
}

/* catch_up: whole instructions, never past the target nor the S-CPU's frontier */
static void test_frontier(const char *model) {
  Rig r; rig_init(&r, model, ORG);
  cpu_cycles(&r.cpu, 0x7e0000, 8, 1000);
  for (uint64_t T = 1000; T < 1400; T += 7) {
    const uint64_t got = core_sa1_catch_up(r.w, T + 300);   /* the target past the frontier */
    CHECK(got <= core_log_frontier(&r.cpu) && got + 2 * 24 > core_log_frontier(&r.cpu) - 0);
    cpu_cycles(&r.cpu, 0x7e0000, 8, T + 8);
  }
  const uint64_t f = core_log_frontier(&r.cpu);
  const uint64_t got = core_sa1_catch_up(r.w, f - 100);
  CHECK(got <= f);
  QmEntry e; uint64_t end = 0; int contiguous = 1;
  while (core_cursor_next(&r.out, &e)) { if (e.start != end && end) contiguous = 0; end = e.start + e.length; }
  CHECK(contiguous && end == got);
  printf("  [behavior %s, timing %s] catch-up stops at whole instructions, never past the S-CPU's frontier\n", model, model);
  rig_free(&r);
}

/* the sequential DMA: 16 bytes ROM -> I-RAM, the S-CPU on WRAM: the CPU stalls; 16 DMA units, each the shape's slot (+ the lead on the first) */
static void test_dma(const char *model) {
  Rig r; rig_init(&r, model, ORG + 0x200);
  cpu_cycles(&r.cpu, 0x7e0000, 8, 40000);
  core_sa1_catch_up(r.w, 38000);
  unsigned n = 0; const DmaShape *ds = sa1_dma_shapes(shape_model_ref(shape_model_find(model)), &n);
  QmEntry e; unsigned bytes = 0, bad = 0, insn_between = 0; int in_dma = 0, after = 0;
  while (core_cursor_next(&r.out, &e)) {
    if (e.kind == QM_UNIT_DMA_SA1) {
      const unsigned want = 2u * (ds[0].slot_by_kind[1] + (bytes == 0 ? ds[0].lead_by_kind[1] : 0));
      if (e.length != want) { if (bad++ < 3) fprintf(stderr, "  [%s] DMA byte %u: %llu clocks, want %u\n", model, bytes, (unsigned long long)e.length, want); }
      bytes++; in_dma = 1;
      if (after) insn_between++;
    } else if (e.kind == QM_UNIT_INSN && in_dma) after = 1;
  }
  CHECK(bytes == 16 && bad == 0 && insn_between == 0);
  CHECK(sa1_dev_read(r.sa1, 0x000100) == 7 && sa1_dev_read(r.sa1, 0x00010f) == 15 * 13 + 7);
  printf("  [behavior %s, timing %s] sequential DMA: 16 byte units of %u clocks (first +%u), the CPU stalled%s\n", model, model, 2 * ds[0].slot_by_kind[1],
         2 * ds[0].lead_by_kind[1], !strcmp(model, "fpga") ? " (fpga: BORROWED from the sequential model)" : "");
  rig_free(&r);
}

/* save/load in the middle of an exchange */
typedef struct Buf { SaveLoadInfo sli; uint8_t *p; size_t n, cap, at; } Buf;
static void save_fn(SaveLoadInfo *sli, void *data, size_t n) {
  Buf *b = (Buf *)sli;
  if (sli->loading) { memcpy(data, b->p + b->at, n); b->at += n; return; }
  if (b->n + n > b->cap) { b->cap = (b->n + n) * 2; b->p = realloc(b->p, b->cap); }
  memcpy(b->p + b->n, data, n); b->n += n;
}
static uint64_t log_hash(CoreCursor *c, uint64_t *count) {
  QmEntry e; uint64_t h = 1469598103934665603ull;
  while (core_cursor_next(c, &e)) { h = (h ^ e.start) * 1099511628211ull; h = (h ^ e.length) * 1099511628211ull; h = (h ^ e.arg) * 1099511628211ull; (*count)++; }
  return h;
}
static void test_save(const char *model) {
  Rig r; rig_init(&r, model, ORG);
  cpu_cycles(&r.cpu, 0x008000, 8, 6000);
  core_sa1_catch_up(r.w, 5000);
  core_sa1_cpu_write(r.w, 0x002209, 0x80, 5004);   /* an exchange in flight: the S-CPU raises the SA-1's IRQ (not enabled: the flag only) */
  { uint64_t c = 0; (void)log_hash(&r.out, &c); }
  Buf b = { { save_fn, NULL, false }, NULL, 0, 0, 0 };
  sa1_saveload(r.sa1, &b.sli); core_sa1_ops.saveload(&r.w->part, &b.sli); core_link_saveload(&r.w->link, &b.sli);   /* the link: the scheduler's walk saves it */
  const uint64_t clock0 = core_sa1_clock(r.w), cpu0 = core_log_frontier(&r.cpu);
  cpu_cycles(&r.cpu, 0x008000, 8, 12000);
  core_sa1_catch_up(r.w, 11000);
  uint64_t n1 = 0; const uint64_t h1 = log_hash(&r.out, &n1);
  /* back: the leaf and the wrapper's state, the SA-1's log back to the saved clock (a fresh log from there) */
  b.at = 0; b.sli.loading = true;
  core_log_restart(&r.cpu, cpu0);   /* the load restarts every member's log at its saved end (core_sched_saveload), the S-CPU's first */
  sa1_saveload(r.sa1, &b.sli); core_sa1_ops.saveload(&r.w->part, &b.sli); core_link_saveload(&r.w->link, &b.sli);
  core_cursor_detach(&r.out); core_log_restart(&r.w->log, clock0); core_part_sync(&r.w->part, &r.w->log);   /* as core_save does */
  core_cursor_attach(&r.out, &r.w->log);
  cpu_cycles(&r.cpu, 0x008000, 8, 12000);   /* the S-CPU runs the same again */
  core_sa1_catch_up(r.w, 11000);
  uint64_t n2 = 0; const uint64_t h2 = log_hash(&r.out, &n2);
  if (!(n1 > 100 && n1 == n2 && h1 == h2)) fprintf(stderr, "  [%s] save/load: before %llu entries %016llx, after %llu %016llx\n", model, (unsigned long long)n1, (unsigned long long)h1, (unsigned long long)n2, (unsigned long long)h2);
  CHECK(n1 > 100 && n1 == n2 && h1 == h2);
  printf("  [behavior %s, timing %s] save/load mid-exchange: %llu entries after the load, the same log\n", model, model, (unsigned long long)n2);
  free(b.p);
  rig_free(&r);
}

/* the S-CPU's write at its own clock: the flag written after the S-CPU's published frontier (an S-CPU instruction in flight) */
static void test_write_at_clock(const char *model) {
  Rig r; rig_init(&r, model, ORG + 0x300);
  cpu_cycles(&r.cpu, 0x7e0000, 8, 3000);
  core_sa1_catch_up(r.w, 3000);
  const uint64_t t = 3000 + 40;   /* the write's clock: five 8-clock cycles into the S-CPU's instruction after the frontier */
  core_sa1_cpu_write(r.w, 0x003000, 0x5a, t);
  cpu_cycles(&r.cpu, 0x7e0000, 8, 6000);
  core_sa1_catch_up(r.w, 6000);
  QmEntry e; uint64_t prev_end = 0, last_end = 0; unsigned reads = 0, stores = 0;
  while (core_cursor_next(&r.out, &e)) {
    if (e.kind == QM_UNIT_INSN && e.reserved == CORE_ACC_READ && e.arg == 0x003000) { prev_end = last_end; last_end = e.start + e.length; reads++; }
    if (e.kind == QM_UNIT_INSN && e.reserved == CORE_ACC_WRITE && e.arg == 0x003002) stores++;   /* the loop ended: the STA after it */
  }
  /* the last read of the flag is the one that saw it (the loop ends there): at or after the write's clock; the one before it, before */
  if (!(reads > 10 && last_end >= t && prev_end < t))
    fprintf(stderr, "  [%s] flag written at %llu: %u reads, the one that saw it ends at %llu, the one before at %llu\n", model, (unsigned long long)t, reads,
            (unsigned long long)last_end, (unsigned long long)prev_end);
  CHECK(reads > 10 && last_end >= t && prev_end < t && stores == 1);
  rig_free(&r);
  /* the release: the held SA-1 starts at the write's clock */
  Rig q; memset(&q, 0, sizeof q);
  q.rom = make_rom(); q.bw = calloc(BW_SIZE, 1);
  q.sa1 = sa1_create(q.rom, ROM_SIZE, q.bw, BW_SIZE); sa1_reset(q.sa1);
  core_log_init(&q.cpu, 0);
  q.w = calloc(1, sizeof *q.w);
  CHECK(core_sa1_init(q.w, q.sa1, &q.cpu, shape_model_find(model)));
  core_cursor_attach(&q.out, &q.w->log);
  core_sa1_cpu_write(q.w, 0x002203, 0x00, 0); core_sa1_cpu_write(q.w, 0x002204, 0x83, 0);
  cpu_cycles(&q.cpu, 0x7e0000, 8, 1000);
  core_sa1_catch_up(q.w, 1000);
  core_sa1_cpu_write(q.w, 0x002200, 0x00, 1030);   /* in the S-CPU's instruction after the frontier */
  cpu_cycles(&q.cpu, 0x7e0000, 8, 3000);
  core_sa1_catch_up(q.w, 3000);
  uint64_t first = UINT64_MAX;
  while (core_cursor_next(&q.out, &e)) if (e.kind == QM_UNIT_INSN && first == UINT64_MAX) first = e.start;
  if (first != 1030) fprintf(stderr, "  [%s] released at 1030: the first instruction starts at %llu\n", model, (unsigned long long)first);
  CHECK(first == 1030);
  printf("  [behavior %s, timing %s] S-CPU writes take effect at their clock: the flag written at %llu is first seen by the read ending at %llu (the one before ends at %llu); "
         "released at 1030, the first instruction starts at %llu\n", model, model, (unsigned long long)t, (unsigned long long)last_end, (unsigned long long)prev_end,
         (unsigned long long)first);
  rig_free(&q);
}

/* ---- the bsnes synchronization points (SCPU-30 / SA1-14): the SA-1 catches up at the S-CPU's synchronized steps and at each scanline start, not over its internal
 * cycles and refresh (cpu/timing.cpp:18-83 step<N,Synchronize>, 96-100 scanline(); cpu/memory.cpp:1-7 idle() is step<6,0>). A conflict test at SA-1 time T sees the r.mar
 * the S-CPU has set when it reaches the first synchronization after T: a read's step<speed-4,1>, a write's step<speed,1>, a scanline start. Model written here from
 * the source: the S-CPU's cycles as a hand-made log with internal cycles and a refresh, the SA-1 program of make_rom, every SA-1 cycle's steps against the model. */
typedef struct ScC { unsigned kind; unsigned len; uint32_t addr; } ScC;   /* kind 0 read, 1 write, 2 internal, 3 refresh (40) */
static uint64_t line_grid(void *ctx, uint64_t t) { (void)ctx; return (t + 1363) / 1364 * 1364; }
typedef struct Sync { uint64_t at; uint32_t mar; } Sync;
static unsigned sync_model(const ScC *pat, unsigned np, uint64_t to, int old_rule, Sync *out, unsigned cap) {
  unsigned n = 0; uint64_t t = 0, line = 0; uint32_t mar = 0;
  for (unsigned j = 0; t < to; j = (j + 1) % np) {
    const ScC *c = &pat[j];
    const unsigned len = c->kind == 3 ? 40 : c->len;
    while (line <= t && n < cap) { out[n++] = (Sync){ line, mar }; line += 1364; }
    if (c->kind == 0 || c->kind == 1) mar = c->addr;
    if (n < cap) {
      if (c->kind == 0) out[n++] = (Sync){ t + len - 4, mar };
      else if (c->kind == 1) out[n++] = (Sync){ t + len, mar };
      else if (old_rule && c->kind == 2) out[n++] = (Sync){ t + len, mar };   /* the table rule before: an internal cycle synchronized at its end */
    }
    t += len;
  }
  return n;
}
static uint32_t sync_mar(const Sync *s, unsigned n, uint64_t T) { for (unsigned i = 0; i < n; i++) if (s[i].at > T) return s[i].mar; return n ? s[n - 1].mar : 0; }
static unsigned sync_steps(const Sync *s, unsigned n, unsigned type, uint32_t addr, uint64_t t) {
  if (type == CORE_ACC_IDLE) return 1;
  static const unsigned base[4] = { 1, 1, 2, 1 }, tests[4] = { 0, 1, 2, 2 };
  const unsigned mem = sa1_class(addr, 0);
  unsigned c = base[mem]; uint64_t T = t + 2 * base[mem];
  for (unsigned i = 0; i < tests[mem]; i++) if (cpu_class(sync_mar(s, n, T)) == mem) { c++; T += 2; }
  return c;
}
static void test_sync(void) {
  static const ScC pat[] = {
    { 0, 8, 0x008000 }, { 2, 6, 0 }, { 2, 6, 0 }, { 0, 8, 0x7e0000 }, { 1, 6, 0x003000 }, { 2, 6, 0 }, { 3, 40, 0 }, { 0, 8, 0x006000 }, { 0, 8, 0x008000 },
    { 2, 6, 0 }, { 0, 6, 0x003001 }, { 1, 8, 0x7e0001 }, { 2, 6, 0 }, { 2, 6, 0 }, { 2, 6, 0 }, { 0, 8, 0x7e0002 }, { 3, 40, 0 }, { 1, 8, 0x006001 },
  };
  const unsigned np = sizeof pat / sizeof *pat;
  Rig r; rig_init(&r, "bsnes", ORG);
  r.w->line_after = line_grid;
  for (uint64_t t = 0, j = 0; t < 20000; j++) {
    const ScC *c = &pat[j % np];
    const unsigned len = c->kind == 3 ? 40 : c->len;
    QmEntry e = { t, len, 0, 0, c->addr, c->kind == 3 ? QM_EVENT_HALT_REFRESH : QM_UNIT_INSN, QM_PART_SCPU,
                  (uint16_t)(c->kind == 0 ? CORE_ACC_READ : c->kind == 1 ? CORE_ACC_WRITE : CORE_ACC_IDLE) };
    if (c->kind == 3) e.pos = 0;
    core_log_append(&r.cpu, &e);
    t += len;
  }
  core_sa1_catch_up(r.w, 18000);
  static Sync sy[4096], sy_old[4096];
  const unsigned n = sync_model(pat, np, 20000, 0, sy, 4096), n_old = sync_model(pat, np, 20000, 1, sy_old, 4096);
  QmEntry e; QmEntry piece[32]; unsigned npc = 0, bad = 0, cycles = 0, differs_from_old = 0;
  for (int more = 1; more;) {
    more = core_cursor_next(&r.out, &e);
    if (more && e.kind == QM_UNIT_INSN && e.unit_offset != 0) { if (npc < 32) piece[npc++] = e; continue; }
    if (npc) {
      const uint8_t op = r.rom[piece[0].arg & 0x7fff];
      for (unsigned i = 0; i < npc; i++) {
        unsigned want = sync_steps(sy, n, piece[i].reserved, piece[i].arg, piece[i].start);
        const unsigned old = sync_steps(sy_old, n_old, piece[i].reserved, piece[i].arg, piece[i].start);
        if (i == npc - 1 && op == 0x4c) {   /* JMP into ROM: idleJump = step + a conflict step when the S-CPU is on ROM (sa1/memory.cpp:6-14) */
          const uint64_t T = piece[i].start + 2ull * want + 2;
          want += 1 + (cpu_class(sync_mar(sy, n, T)) == M_ROM);
        } else differs_from_old += want != old;
        if (piece[i].length != 2ull * want && bad++ < 6)
          fprintf(stderr, "  [bsnes] sync model: insn %06x cycle %u (%06x type %u) at %llu: %llu clocks, want %u\n", piece[i].arg, i, piece[i].arg, piece[i].reserved,
                  (unsigned long long)piece[i].start, (unsigned long long)piece[i].length, 2 * want);
        cycles++;
      }
      npc = 0;
    }
    if (more && e.kind == QM_UNIT_INSN) piece[npc++] = e;
  }
  CHECK(bad == 0 && cycles > 500 && differs_from_old > 5);   /* the pattern reaches cycles the earlier rule (internal cycles synchronize) priced differently */
  printf("  [bsnes] SA-1 steps follow the S-CPU's synchronized steps and scanline starts: %u cycles, %u where an internal cycle synchronizing would differ\n", cycles, differs_from_old);
  rig_free(&r);
}

/* SA-1-13: the I-RAM write protection is the execution model's rule (sa1_iram_protect): protected = a write to a page whose SIWP / CIWP bit is clear is dropped;
 * unprotected = every write lands (bsnes v115 sa1/iram.cpp:15-37). Both writers: the S-CPU's write ($3000-$37FF, SIWP $2229) and the SA-1's own store
 * (the polling program's STA $3002 once the S-CPU has written its flag, CIWP $222A). Page 0 is written; the mask opens it or not. */
static void test_iram_protect(const char *model) {
  const ShapeScpuPoints *x = shape_model_scpu(shape_model_find(model));
  for (unsigned open = 0; open < 2; open++) {
    Rig r; rig_init(&r, model, ORG + 0x300);
    const uint8_t mask = open ? 0x01 : 0x00;
    cpu_cycles(&r.cpu, 0x7e0000, 8, 3000);
    core_sa1_cpu_write(r.w, 0x002229, mask, 3000);       /* SIWP */
    sa1_dev_write(r.sa1, 0x00222a, mask);                /* CIWP: a register the SA-1 side writes */
    core_sa1_catch_up(r.w, 3000);
    core_sa1_cpu_write(r.w, 0x003100, 0x77, 3040);       /* the S-CPU's write: page 1 (never opened by this mask) */
    core_sa1_cpu_write(r.w, 0x003000, 0x5a, 3040);       /* the S-CPU's write: page 0 */
    cpu_cycles(&r.cpu, 0x7e0000, 8, 9000);
    core_sa1_catch_up(r.w, 9000);                        /* the SA-1 saw the flag (if it landed) and stored it at $3002 */
    const uint8_t *ir = sa1_cpu_memory_ptr(r.sa1, 0, 0x3000);
    const uint8_t cpu0 = ir[0], cpu1 = ir[0x100], sa1w = ir[2];
    const uint8_t want_cpu0 = !x->sa1_iram_protect || open ? 0x5a : 0, want_cpu1 = !x->sa1_iram_protect ? 0x77 : 0;
    const uint8_t want_sa1 = !x->sa1_iram_protect || open ? (want_cpu0 ? 0x5a : 0) : 0;
    if (cpu0 != want_cpu0 || cpu1 != want_cpu1 || sa1w != want_sa1)
      fprintf(stderr, "  [%s] iram protect %u, mask %02x: S-CPU page 0 %02x (want %02x), page 1 %02x (want %02x), SA-1 store %02x (want %02x)\n", model, x->sa1_iram_protect, mask,
              cpu0, want_cpu0, cpu1, want_cpu1, sa1w, want_sa1);
    CHECK(cpu0 == want_cpu0 && cpu1 == want_cpu1 && sa1w == want_sa1);
    rig_free(&r);
  }
}

/* SA1-04: the SA-1's interrupt entry (bsnes sa1/sa1.cpp:45-55 SA1::interrupt overrides R65816::interrupt): read PC, idle, the pushes; no vector read and no idleJump, so no
 * jump extra into ROM; MesenCE and the RTL have none either. An entry's cycles are what the model of the reference's cycle lengths gives: nothing past the cycle list
 * (the S-CPU on WRAM, every cycle 1 SA-1 clock). The IRQ: CIE ($220A, the SA-1's register) bit 7, the S-CPU's CCNT bit 7; the handler at $8420 in ROM. */
static void test_entry(const char *model, int mi) {
  Rig r; rig_init(&r, model, ORG + 0x400);
  cpu_cycles(&r.cpu, 0x7e0000, 8, 3000);
  core_sa1_cpu_write(r.w, 0x002207, 0x20, 100); core_sa1_cpu_write(r.w, 0x002208, 0x84, 100);   /* CIV = $8420 */
  sa1_dev_write(r.sa1, 0x00220a, 0x80);                                                      /* CIE: the S-CPU's IRQ line enabled */
  core_sa1_catch_up(r.w, 3000);
  core_sa1_cpu_write(r.w, 0x002200, 0x80, 3000);                                             /* CCNT bit 7: the S-CPU raises the SA-1's IRQ */
  cpu_cycles(&r.cpu, 0x7e0000, 8, 9000);
  core_sa1_catch_up(r.w, 9000);
  Ref ref = { mi, mi, 0x7e0000, 8, M_OTHER };
  QmEntry e, piece[32]; unsigned np = 0, entries = 0, bad = 0;
  for (int more = 1; more;) {
    more = core_cursor_next(&r.out, &e);
    if (more && e.kind == QM_UNIT_INSN && e.unit_offset != 0) { if (np < 32) piece[np++] = e; continue; }
    if (np >= 5 && piece[0].reserved == CORE_ACC_READ && piece[1].reserved == CORE_ACC_IDLE && piece[2].reserved == CORE_ACC_WRITE && piece[3].reserved == CORE_ACC_WRITE &&
        piece[4].reserved == CORE_ACC_WRITE) {   /* an interrupt entry: read PC, idle, three pushes (emulation mode), then MesenCE / the RTL's two vector reads */
      entries++;
      if (np != (mi == 0 ? 5u : 7u) && bad++ < 4) fprintf(stderr, "  [%s] interrupt entry at %06x: %u cycles, want %u (the vector read: only MesenCE and the RTL make it)\n", model, piece[0].arg, np, mi == 0 ? 5u : 7u);
      for (unsigned i = 0; i < np; i++) {
        const unsigned want = ref_cycle(&ref, piece[i].reserved, piece[i].arg, piece[i].start);
        if (piece[i].length != 2ull * want && bad++ < 4) fprintf(stderr, "  [%s] interrupt entry at %06x cycle %u: %llu clocks, want %u\n", model, piece[0].arg, i, (unsigned long long)piece[i].length, 2 * want);
      }
    }
    np = 0;
    if (more && e.kind == QM_UNIT_INSN) piece[np++] = e;
  }
  CHECK(entries >= 1 && bad == 0);
  rig_free(&r);
}

int main(void) {
  static const char *models[3] = { "bsnes", "fpga", "mesence" };
  for (int m = 0; m < 3; m++) {
    setenv("SNESRECOMP_EXEC_MODEL", models[m], 1);   /* the pair: behavior = timing = models[m] (--model sets only timing until fix/model-pair) */
    CHECK(snes_behavior_ref() == (m == 0 ? SNES_BEHAVIOR_BSNES : m == 1 ? SNES_BEHAVIOR_FPGA : SNES_BEHAVIOR_MESENCE));
    CHECK(shape_model_find(models[m]) && shape_model_ref(shape_model_find(models[m])) == (ShapeRef)(m == 2 ? 2 : m));
    test_costs(models[m], m, 0x7e0000, 8);    /* WRAM: no conflict */
    test_costs(models[m], m, 0x008000, 8);    /* ROM */
    test_costs(models[m], m, 0x003000, 6);    /* I-RAM (6-clock cycles) */
    test_costs(models[m], m, 0x006000, 8);    /* BW-RAM */
    test_frontier(models[m]);
    test_dma(models[m]);
    test_save(models[m]);
    test_write_at_clock(models[m]);
    test_iram_protect(models[m]);
    test_entry(models[m], m);
  }
  test_sync();
  printf("core sa1 wrapper: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail != 0;
}
