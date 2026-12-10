/*
 * interp816.c — 65816 interpreter core (the interpreter-fallback tier).
 *
 * Vendored from LakeSnes (https://github.com/angelo-wf/lakesnes), MIT,
 * Copyright (c) 2021-2023 angelo_wf and contributors.
 * See THIRD_PARTY_ATTRIBUTION.md.
 *
 * snesrecomp adaptation: Interp816 / interp816_ namespace; caller-supplied
 * callback memory bus (no direct snes_cpuRead/Write); debug instrumentation
 * (pc_hist / DumpCpuHistory / top-of-doOpcode assert) stripped; BRK can use
 * historical fallback-tier marker behavior or architectural vectoring. See
 * docs/MULTI_TIER.md.
 */
#if defined(__linux__) && !defined(_GNU_SOURCE)
#define _GNU_SOURCE 1
#endif

#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#ifndef _WIN32
#include <time.h>
#endif
#include "interp816.h"
#include "timing_ref.h"
#include "behavior_variant.h"

static const int cyclesPerOpcode[256] = {
  7, 6, 7, 4, 5, 3, 5, 6, 3, 2, 2, 4, 6, 4, 6, 5,
  2, 5, 5, 7, 5, 4, 6, 6, 2, 4, 2, 2, 6, 4, 7, 5,
  6, 6, 8, 4, 3, 3, 5, 6, 4, 2, 2, 5, 4, 4, 6, 5,
  2, 5, 5, 7, 4, 4, 6, 6, 2, 4, 2, 2, 4, 4, 7, 5,
  6, 6, 2, 4, 7, 3, 5, 6, 3, 2, 2, 3, 3, 4, 6, 5,
  2, 5, 5, 7, 7, 4, 6, 6, 2, 4, 3, 2, 4, 4, 7, 5,
  6, 6, 6, 4, 3, 3, 5, 6, 4, 2, 2, 6, 5, 4, 6, 5,
  2, 5, 5, 7, 4, 4, 6, 6, 2, 4, 4, 2, 6, 4, 7, 5,
  3, 6, 4, 4, 3, 3, 3, 6, 2, 2, 2, 3, 4, 4, 4, 5,
  2, 6, 5, 7, 4, 4, 4, 6, 2, 5, 2, 2, 4, 5, 5, 5,
  2, 6, 2, 4, 3, 3, 3, 6, 2, 2, 2, 4, 4, 4, 4, 5,
  2, 5, 5, 7, 4, 4, 4, 6, 2, 4, 2, 2, 4, 4, 4, 5,
  2, 6, 3, 4, 3, 3, 5, 6, 2, 2, 2, 3, 4, 4, 6, 5,
  2, 5, 5, 7, 6, 4, 6, 6, 2, 4, 3, 3, 6, 4, 7, 5,
  2, 6, 3, 4, 3, 3, 5, 6, 2, 2, 2, 3, 4, 4, 6, 5,
  2, 5, 5, 7, 5, 4, 6, 6, 2, 4, 4, 2, 8, 4, 7, 5
};

static uint8_t interp816_read(Interp816* cpu, uint32_t adr);
static void interp816_write(Interp816* cpu, uint32_t adr, uint8_t val);
static uint8_t interp816_readOpcode(Interp816* cpu);
static uint16_t interp816_readOpcodeWord(Interp816* cpu);
static void interp816_setZN(Interp816* cpu, uint16_t value, bool byte);
static void interp816_doBranch(Interp816* cpu, uint8_t value, bool check);
static uint8_t interp816_pullByte(Interp816* cpu);
static void interp816_pushByte(Interp816* cpu, uint8_t value);
static uint16_t interp816_pullWord(Interp816* cpu);
static void interp816_pushWord(Interp816* cpu, uint16_t value);
static uint16_t interp816_readWord(Interp816* cpu, uint32_t adrl, uint32_t adrh);
static void interp816_writeWord(Interp816* cpu, uint32_t adrl, uint32_t adrh, uint16_t value, bool reversed);


// addressing modes and opcode functions not declared, only used after defintions

/* cfg `mod_operand`: the operand bytes of the current immediate, when a mod
 * has replaced them. Set by interp816_adrImm, dropped at the next opcode. */
static Interp816OperandOverride s_operand_override;
typedef struct { Interp816 *cpu; uint32_t lo, hi; uint16_t value; } Interp816Imm;
static Interp816Imm s_imm;

void interp816_set_operand_override(Interp816OperandOverride fn) {
  s_operand_override = fn;
  s_imm.cpu = NULL;
}

static uint8_t interp816_read(Interp816* cpu, uint32_t adr) {
  if(s_imm.cpu == cpu) {
    if(adr == s_imm.lo) return (uint8_t)s_imm.value;
    if(adr == s_imm.hi) return (uint8_t)(s_imm.value >> 8);
  }
  return cpu->read(cpu->mem, adr);
}

static void interp816_write(Interp816* cpu, uint32_t adr, uint8_t val) {
  cpu->write(cpu->mem, adr, val);
}

/* An internal cycle, reported where the 65816 spends it (WDC W65C816S data
 * sheet, table 5-7). Pure timing: no state changes. */
static inline void interp816_idle(Interp816* cpu) {
  if(cpu->idle) cpu->idle(cpu->mem);
}

void interp816_set_idle_handler(Interp816 *cpu, void (*idle)(void *mem)) {
  if(cpu) cpu->idle = idle;
}

/* Internal cycles of an instruction that come right after the opcode fetch
 * (implied operations, pushes, pulls, returns) and at its end (REP/SEP after
 * the operand, RTS after the pulls, BRA and BRL, block moves). Others sit between
 * bus cycles and are reported in place. */
static const uint8_t kIdleAfterOpcode[256] = {
  [0x08]=1,[0x0a]=1,[0x0b]=1,[0x18]=1,[0x1a]=1,[0x1b]=1,[0x28]=2,[0x2a]=1,[0x2b]=2,
  [0x38]=1,[0x3a]=1,[0x3b]=1,[0x40]=2,[0x48]=1,[0x4a]=1,[0x4b]=1,[0x58]=1,[0x5a]=1,
  [0x5b]=1,[0x60]=2,[0x68]=2,[0x6a]=1,[0x6b]=2,[0x78]=1,[0x7a]=2,[0x7b]=1,[0x88]=1,
  [0x8a]=1,[0x8b]=1,[0x98]=1,[0x9a]=1,[0x9b]=1,[0xa8]=1,[0xaa]=1,[0xab]=2,[0xb8]=1,
  [0xba]=1,[0xbb]=1,[0xc8]=1,[0xca]=1,[0xcb]=2,[0xd8]=1,[0xda]=1,[0xdb]=2,[0xe8]=1,
  [0xea]=1,[0xeb]=2,[0xf8]=1,[0xfa]=2,[0xfb]=1,
};
/* The implied two-cycle opcodes whose internal cycle becomes a read of the program counter (PC not moved) when an
 * interrupt is pending in that last cycle (bsnes idleIRQ): flag, transfer and increment/decrement operations, shifts of A,
 * NOP and XCE. */
static const uint8_t kIdleIrq[256] = {
  [0x18]=1,[0x38]=1,[0x58]=1,[0x78]=1,[0xb8]=1,[0xd8]=1,[0xf8]=1,
  [0xaa]=1,[0xa8]=1,[0x8a]=1,[0x9b]=1,[0x98]=1,[0xbb]=1,[0x5b]=1,[0x1b]=1,[0x7b]=1,[0x3b]=1,[0xba]=1,[0x9a]=1,
  [0x1a]=1,[0x3a]=1,[0xe8]=1,[0xc8]=1,[0xca]=1,[0x88]=1,[0x0a]=1,[0x4a]=1,[0x2a]=1,[0x6a]=1,[0xea]=1,[0xfb]=1,
};
static const uint8_t kIdleAtEnd[256] = {
  [0x44]=2,[0x54]=2,[0x60]=1,[0x80]=1,[0x82]=1,[0xc2]=1,[0xe2]=1,
};

static const Interp816Ops *interp816_select_ops(void);

Interp816* interp816_init(void* mem, Interp816ReadHandler read, Interp816WriteHandler write) {
  Interp816* cpu = malloc(sizeof(Interp816));
  memset(cpu, 0, sizeof(Interp816));
  cpu->mem = mem;
  cpu->read = read;
  cpu->write = write;
  cpu->brkHookEnabled = true;
  cpu->ops = interp816_select_ops();
  return cpu;
}

void interp816_free(Interp816* cpu) {
  free(cpu);
}

void interp816_reset(Interp816* cpu) {
  if(s_imm.cpu == cpu) s_imm.cpu = NULL;
  cpu->a = 0;
  cpu->x = 0;
  cpu->y = 0;
  cpu->sp = 0x100;
  cpu->pc = interp816_read(cpu, 0xfffc) | (interp816_read(cpu, 0xfffd) << 8);
  cpu->dp = 0;
  cpu->k = 0;
  cpu->db = 0;
  cpu->c = false;
  cpu->z = false;
  cpu->v = false;
  cpu->n = false;
  cpu->i = true;
  cpu->d = false;
  cpu->xf = true;
  cpu->mf = true;
  cpu->e = true;
  cpu->irqWanted = false;
  cpu->nmiWanted = false;
  cpu->waiting = false;
  cpu->stopped = false;
  cpu->cyclesUsed = 0;
  cpu->irqSample = 0;
}

void interp816_set_brk_hook_enabled(Interp816 *cpu, bool enabled) {
  if (cpu) cpu->brkHookEnabled = enabled;
}

void interp816_saveload(Interp816 *cpu, SaveLoadInfo *sli) {
  sli->func(sli, &cpu->a, offsetof(Interp816, cyclesUsed) - offsetof(Interp816, a));
}

/* Current opcode PC (PB:PC of the opcode byte). Updated every interpreted
 * instruction so WRAM write-watches can name the store site under LLE. */
uint32_t g_interp816_cur_pc = 0;

#ifdef SNES_COSIM
/* Always-on per-instruction ring (dev-only, cosim builds). Captures the exact
 * (pc, opcode, A-in/A-out, M-flag) trajectory so a codegen-vs-interp A-register
 * divergence can be localized to a single instruction by querying the window of
 * interest (ring-buffer discipline; never arm-then-step). Dumped via the cosim
 * server `itrace` command. */
typedef struct { uint32_t pc; uint8_t op; uint8_t mf; uint8_t xf;
                 uint16_t a_in, a_out, x, y; } I816RingEnt;
#define I816_RING_N (1u << 19)
static I816RingEnt g_i816_ring[I816_RING_N];
static uint64_t    g_i816_ring_head = 0;
void interp816_dump_ring(const char* path, long n) {
  FILE* f = fopen(path, "w");
  if (!f) return;
  uint64_t head = g_i816_ring_head;
  long avail = head < (uint64_t)I816_RING_N ? (long)head : (long)I816_RING_N;
  if (n <= 0 || n > avail) n = avail;
  for (long i = n; i > 0; i--) {
    I816RingEnt* e = &g_i816_ring[(head - (uint64_t)i) & (I816_RING_N - 1)];
    fprintf(f, "%06X op=%02X mf=%d xf=%d a_in=%04X a_out=%04X x=%04X y=%04X\n",
            e->pc, e->op, e->mf, e->xf, e->a_in, e->a_out, e->x, e->y);
  }
  fclose(f);
}
#endif

/* Always-on interpreter execution tally: instructions and guest cycles
 * actually run by the 65816 interpreter tier. Divided by g_cpu.master_cycles
 * (total guest cycles, AOT+interp) this gives the mode-independent fraction
 * of execution that is NOT statically recompiled. Read via interp816_*_total. */
uint64_t snesrecomp_host_now_ns(void) {
#ifdef _WIN32
    /* QPC without pulling windows.h into this file. kernel32.lib is linked by
     * default, so declaring the imports directly is safe. */
    typedef union { long long QuadPart; } T_LARGE_INT;
    int (__cdecl *qpc_fn)(T_LARGE_INT *) = (void *)0;
    int (__cdecl *qpf_fn)(T_LARGE_INT *) = (void *)0;
    {
        /* Link-time import: kernel32.lib exports these by name. */
        extern int __cdecl QueryPerformanceCounter(T_LARGE_INT *);
        extern int __cdecl QueryPerformanceFrequency(T_LARGE_INT *);
        static double s_scale = -1.0;
        if (s_scale < 0.0) {
            T_LARGE_INT f; f.QuadPart = 0;
            s_scale = (QueryPerformanceFrequency(&f) && f.QuadPart > 0)
                          ? 1e9 / (double)f.QuadPart : 0.0;
        }
        T_LARGE_INT c; c.QuadPart = 0;
        if (s_scale > 0.0 && QueryPerformanceCounter(&c))
            return (uint64_t)((double)c.QuadPart * s_scale);
    }
    (void)qpc_fn; (void)qpf_fn;
    return 0;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
#endif
}

static uint64_t s_interp816_insns;
static uint64_t s_interp816_cycles;
#ifdef SNESRECOMP_INTERP_PROFILE
uint64_t s_interp816_opcodes_run = 0; /* dev perf: per-bridge-call opcode count */
#endif
uint64_t interp816_insns_total(void)  { return s_interp816_insns; }
uint64_t interp816_cycles_total(void) { return s_interp816_cycles; }

static uint64_t s_domain_cycles[INTERP816_DOMAIN_COUNT];
static uint64_t s_domain_insns[INTERP816_DOMAIN_COUNT];
void interp816_account(Interp816Domain domain, uint64_t cycles) {
  if ((unsigned)domain >= INTERP816_DOMAIN_COUNT) return;
  s_domain_cycles[domain] += cycles;
  s_domain_insns[domain]++;
}
void interp816_account_n(Interp816Domain domain, uint64_t cycles, uint64_t insns) {
  if ((unsigned)domain >= INTERP816_DOMAIN_COUNT) return;
  s_domain_cycles[domain] += cycles;
  s_domain_insns[domain] += insns;
}
uint64_t interp816_domain_cycles(Interp816Domain domain) {
  return (unsigned)domain < INTERP816_DOMAIN_COUNT ? s_domain_cycles[domain] : 0;
}
uint64_t interp816_domain_insns(Interp816Domain domain) {
  return (unsigned)domain < INTERP816_DOMAIN_COUNT ? s_domain_insns[domain] : 0;
}

/* ── Always-on interpreted-execution map, by 256-byte guest page ───────────
 *
 * interp_stats answers "how much of the guest is interpreted"; it cannot
 * answer "WHICH code". Without that second answer a coverage burndown is
 * guesswork: a session reads 99% interpreted, picks the routine it happens to
 * be looking at, and finds out after a regen whether that was the dominant
 * class. This is the instrument that names the class BEFORE the work.
 *
 * Accumulated from instruction zero in every configuration, Release included
 * (PRINCIPLES.md, "Always-On Rings, Never Arm-and-Hope"): a probe queries the
 * window it cares about, it never arms a recorder and re-runs a workload.
 * Page granularity (pc24 >> 8) is 64K counters -- 1 MB of BSS, one indexed
 * 64-bit add per interpreted instruction, which is noise beside the
 * interpreter's own per-opcode cost -- and it is fine enough to name a
 * routine against the cfg symbol map while being immune to the aliasing a
 * hashed-PC sampler suffers from.
 *
 * Cycles, not instructions, is the headline: it is the same unit
 * interp_stats divides by (g_cpu.cycles), so a page's share here is directly
 * comparable to the whole-run interpreted share. Instructions are kept beside
 * it because a page that is all long-cycle opcodes and a page that is a tight
 * two-cycle loop want different fixes. */
#define INTERP816_PAGE_COUNT 0x10000u
/* Build switches (rule 6: no per-instruction diagnostics in a release build).
 *   SNESRECOMP_INTERP_PROFILE      the dev samplers: PC hash sampler (SNESRECOMP_PHASE_MS), opcode-cost histogram
 *                                  (SNESRECOMP_INTERP_OPCODE_HIST), the per-bridge-call opcode counter.
 *   SNESRECOMP_INTERP_PAGE_TALLY   the per-page cycle/instruction map read by the debug server; defaults on with the
 *                                  profile build or the debug rings (SNESRECOMP_TRACE), off in release. A test that
 *                                  reads the tallies sets it to 1 on its command line.
 * With a switch off the accessors return 0 and the code is not compiled; emulated state is not involved. */
#ifndef SNESRECOMP_INTERP_PAGE_TALLY
#if defined(SNESRECOMP_INTERP_PROFILE) || (defined(SNESRECOMP_TRACE) && SNESRECOMP_TRACE)
#define SNESRECOMP_INTERP_PAGE_TALLY 1
#else
#define SNESRECOMP_INTERP_PAGE_TALLY 0
#endif
#endif
#if SNESRECOMP_INTERP_PAGE_TALLY
static uint64_t s_interp_page_cycles[INTERP816_PAGE_COUNT];
static uint64_t s_interp_page_insns[INTERP816_PAGE_COUNT];
#endif

uint64_t interp816_page_cycles(unsigned page) {
#if SNESRECOMP_INTERP_PAGE_TALLY
    return page < INTERP816_PAGE_COUNT ? s_interp_page_cycles[page] : 0;
#else
    (void)page;
    return 0;
#endif
}
uint64_t interp816_page_insns(unsigned page) {
#if SNESRECOMP_INTERP_PAGE_TALLY
    return page < INTERP816_PAGE_COUNT ? s_interp_page_insns[page] : 0;
#else
    (void)page;
    return 0;
#endif
}
unsigned interp816_page_count(void) { return INTERP816_PAGE_COUNT; }

#ifdef SNESRECOMP_INTERP_PROFILE
/* Dev hotspot sampler (SNESRECOMP_PHASE_MS): top EXACT PCs executed by the
 * interpreter, dumped via interp816_perf_dump(). Keyed by a 12-bit hash of
 * the full pc24 so the dump shows the precise hot instruction, not a page. */
#define INTERP_PC_BUCKETS 4096
static uint32_t s_pc_buckets[INTERP_PC_BUCKETS];
static uint32_t s_pc24[INTERP_PC_BUCKETS];
static uint32_t s_pc_bucket_total = 0;
static uint32_t s_pc_sample_skip = 0;
static uint32_t s_oh_count[256], s_oh_tot[256]; /* per-opcode: samples, host-ns */
static uint32_t s_oh_sample; /* 1-in-64 probe counter */
static int s_oh_on = -1;
#define OPCODE_HIST_BEGIN() do { uint64_t _oh_t0 = 0; if (s_oh_on < 0) { const char *_e = getenv("SNESRECOMP_INTERP_OPCODE_HIST"); s_oh_on = (_e && _e[0] && _e[0] != '0') ? 1 : 0; } int _oh_s = (s_oh_on == 1 && (s_oh_sample++ & 63u) == 0); if (_oh_s) _oh_t0 = snesrecomp_host_now_ns();
#define OPCODE_HIST_END(_op) if (_oh_s) { uint64_t _dt = snesrecomp_host_now_ns() - _oh_t0; s_oh_count[(_op)]++; s_oh_tot[(_op)] += (uint32_t)(_dt < 0xFFFFFFFFu ? _dt : 0xFFFFFFFFu); } } while(0)
void interp816_perf_dump(void) {
    uint32_t idx[INTERP_PC_BUCKETS];
    for (int i = 0; i < INTERP_PC_BUCKETS; i++) idx[i] = i;
    for (int i = 1; i < INTERP_PC_BUCKETS; i++) {
        uint32_t v = idx[i]; int j = i - 1;
        while (j >= 0 && s_pc_buckets[idx[j]] < s_pc_buckets[v]) { idx[j+1] = idx[j]; j--; }
        idx[j+1] = v;
    }
    fprintf(stderr, "[phase] top interp PCs (sampled %u):\n", s_pc_bucket_total);
    for (int k = 0; k < 16 && k < INTERP_PC_BUCKETS; k++) {
        int i = idx[k];
        if (!s_pc_buckets[i]) break;
        fprintf(stderr, "  $%06X  %u (%.1f%%)\n", s_pc24[i],
                s_pc_buckets[i], 100.0 * s_pc_buckets[i] / s_pc_bucket_total);
    }
    memset(s_pc_buckets, 0, sizeof(s_pc_buckets));
    memset(s_pc24, 0, sizeof(s_pc24));
    s_pc_bucket_total = 0;
}

/* Dump the opcode-cost histogram (SNESRECOMP_INTERP_OPCODE_HIST) sorted by
 * total host-ns, with per-opcode sample count and avg ns/opcode. */
void interp816_opcode_hist_dump(void) {
    uint64_t sum = 0;
    int cnt = 0;
    int idx[256];
    for (int i = 0; i < 256; i++) {
        idx[i] = i;
        sum += s_oh_tot[i];
        cnt += s_oh_count[i];
    }
    for (int i = 1; i < 256; i++) {
        uint32_t v = idx[i];
        int j = i - 1;
        while (j >= 0 && s_oh_tot[idx[j]] < s_oh_tot[v]) { idx[j+1] = idx[j]; j--; }
        idx[j+1] = v;
    }
    fprintf(stderr, "[opcode_hist] samples=%d totalhost_ns=%llu\n",
            cnt, (unsigned long long)sum);
    for (int k = 0; k < 24 && k < 256; k++) {
        int i = idx[k];
        if (!s_oh_count[i]) break;
        fprintf(stderr, "  op=%02X cnt=%u tot_ns=%u avg=%llu (%.1f%%)\n",
                i, s_oh_count[i], s_oh_tot[i],
                (unsigned long long)(s_oh_tot[i] / (s_oh_count[i] ? s_oh_count[i] : 1)),
                100.0 * s_oh_tot[i] / (sum ? sum : 1));
    }
    memset(s_oh_count, 0, sizeof(s_oh_count));
    memset(s_oh_tot, 0, sizeof(s_oh_tot));
}

#endif /* SNESRECOMP_INTERP_PROFILE */

/* The four power/interrupt request flags (irqWanted, nmiWanted, waiting, stopped) are adjacent bytes: one load of
 * the four is the "pending word". Zero (the case of nearly every instruction) is the only thing the step tests;
 * the cases are sorted out in interp816_runPending. The word is read from the flags themselves, so a flag set or
 * cleared anywhere (WAI/STP, an interrupt taken, the SA-1 control writes) is seen at once and no mirror can go
 * stale (rule 5: no field added to the saved block). */
_Static_assert(sizeof(bool) == 1 && offsetof(Interp816, nmiWanted) == offsetof(Interp816, irqWanted) + 1 &&
               offsetof(Interp816, waiting) == offsetof(Interp816, irqWanted) + 2 &&
               offsetof(Interp816, stopped) == offsetof(Interp816, irqWanted) + 3,
               "Interp816 request flags must be four adjacent bytes");
static inline uint32_t interp816_pendingWord(const Interp816* cpu) {
  uint32_t w;
  memcpy(&w, &cpu->irqWanted, sizeof w);
  return w;
}

/* The old per-flag prologue, run only when the pending word is not zero. Returns true with *ret set when the
 * opcode slot was used up (stopped, still waiting, or an interrupt taken); false to run the opcode. */
bool interp816_irqOpen(const Interp816* cpu) {
  const uint32_t here = ((uint32_t)cpu->k << 16) | cpu->pc;
  return (cpu->irqSample & 0xffffffu) == here && cpu->irqSample ? (cpu->irqSample >> 24) == 1 : !cpu->i;
}



/* `times` runs of one opcode at `pc24` that took `cycles` each, made by a caller that skipped them (a wait loop of the
 * SA-1): the tallies runOpcode would have made. */
void interp816_tally_skipped(uint32_t pc24, unsigned cycles, uint64_t times) {
  s_interp816_insns += times;
  s_interp816_cycles += (uint64_t)cycles * times;
#if SNESRECOMP_INTERP_PAGE_TALLY
  const unsigned pg = (unsigned)((pc24 >> 8) & 0xFFFFu);
  s_interp_page_cycles[pg] += (uint64_t)cycles * times;
  s_interp_page_insns[pg] += times;
#else
  (void)pc24;
#endif
}


static uint8_t interp816_readOpcode(Interp816* cpu) {
  return interp816_read(cpu, (cpu->k << 16) | cpu->pc++);
}

static uint16_t interp816_readOpcodeWord(Interp816* cpu) {
  uint8_t low = interp816_readOpcode(cpu);
  return low | (interp816_readOpcode(cpu) << 8);
}

uint8_t interp816_getFlags(Interp816* cpu) {
  uint8_t val = cpu->n << 7;
  val |= cpu->v << 6;
  val |= cpu->mf << 5;
  val |= cpu->xf << 4;
  val |= cpu->d << 3;
  val |= cpu->i << 2;
  val |= cpu->z << 1;
  val |= cpu->c;
  return val;
}

/* bsnes decides an IRQ at the last cycle of SEI, CLI, PLP, REP and SEP with the I flag from before the instruction changes it.
 * Called by those opcodes just before the flag changes (cpu->pc is already the next slot): records the old I for that slot. */
static inline void interp816_sampleIrq(Interp816* cpu) {
  if(cpu->irqWanted) cpu->irqSample = ((uint32_t)(cpu->i ? 2 : 1) << 24) | ((uint32_t)cpu->k << 16) | cpu->pc;
}

void interp816_setFlags(Interp816* cpu, uint8_t val) {
  cpu->n = val & 0x80;
  cpu->v = val & 0x40;
  cpu->mf = val & 0x20;
  cpu->xf = val & 0x10;
  cpu->d = val & 8;
  cpu->i = val & 4;
  cpu->z = val & 2;
  cpu->c = val & 1;
  if(cpu->e) {
    cpu->mf = true;
    cpu->xf = true;
    cpu->sp = (cpu->sp & 0xff) | 0x100;
  }
  if(cpu->xf) {
    cpu->x &= 0xff;
    cpu->y &= 0xff;
  }
}

static void interp816_setZN(Interp816* cpu, uint16_t value, bool byte) {
  if(byte) {
    cpu->z = (value & 0xff) == 0;
    cpu->n = value & 0x80;
  } else {
    cpu->z = value == 0;
    cpu->n = value & 0x8000;
  }
}

/* A taken short branch in emulation mode that lands on another page spends one more internal cycle (bsnes idle6; the
 * 6502 behavior). BRL has none. */
static void interp816_branchPageCross(Interp816* cpu, uint8_t value) {
  if(cpu->e && (uint8_t)(cpu->pc >> 8) != (uint8_t)((uint16_t)(cpu->pc + (int8_t) value) >> 8)) {
    cpu->cyclesUsed++;
    interp816_idle(cpu);
  }
}

static void interp816_doBranch(Interp816* cpu, uint8_t value, bool check) {
  if(check) {
    cpu->cyclesUsed++; // taken branch: 1 extra cycle
    interp816_branchPageCross(cpu, value);
    interp816_idle(cpu);
    cpu->pc += (int8_t) value;
  }
}

static uint8_t interp816_pullByte(Interp816* cpu) {
  cpu->sp++;
  if(cpu->e) cpu->sp = (cpu->sp & 0xff) | 0x100;
  return interp816_read(cpu, cpu->sp);
}

static void interp816_pushByte(Interp816* cpu, uint8_t value) {
  interp816_write(cpu, cpu->sp, value);
  cpu->sp--;
  if(cpu->e) cpu->sp = (cpu->sp & 0xff) | 0x100;
}

/* The 65816 additions (PEA PEI PER PHD PLD PLB JSL RTL JSR (a,x)) stack with a 16-bit S that does not wrap in the
 * page; in emulation mode S is forced back to page 1 only when the instruction ends. */
static void interp816_pushByteN(Interp816* cpu, uint8_t value) {
  interp816_write(cpu, cpu->sp, value);
  cpu->sp--;
}

static uint8_t interp816_pullByteN(Interp816* cpu) {
  cpu->sp++;
  return interp816_read(cpu, cpu->sp);
}

static void interp816_pushWordN(Interp816* cpu, uint16_t value) {
  interp816_pushByteN(cpu, value >> 8);
  interp816_pushByteN(cpu, value & 0xff);
}

static uint16_t interp816_pullWordN(Interp816* cpu) {
  uint8_t value = interp816_pullByteN(cpu);
  return value | (interp816_pullByteN(cpu) << 8);
}

static void interp816_stackFixE(Interp816* cpu) {
  if(cpu->e) cpu->sp = (cpu->sp & 0xff) | 0x100;
}

static uint16_t interp816_pullWord(Interp816* cpu) {
  uint8_t value = interp816_pullByte(cpu);
  return value | (interp816_pullByte(cpu) << 8);
}

static void interp816_pushWord(Interp816* cpu, uint16_t value) {
  interp816_pushByte(cpu, value >> 8);
  interp816_pushByte(cpu, value & 0xff);
}

static uint16_t interp816_readWord(Interp816* cpu, uint32_t adrl, uint32_t adrh) {
  if(s_imm.cpu == cpu && adrl == s_imm.lo && adrh == s_imm.hi)
    return s_imm.value;
  if(cpu->read_word) {
    uint16_t v;
    if(cpu->read_word(cpu->mem, adrl, adrh, &v)) return v;
  }
  uint8_t value = interp816_read(cpu, adrl);
  return value | (interp816_read(cpu, adrh) << 8);
}

static void interp816_writeWord(Interp816* cpu, uint32_t adrl, uint32_t adrh, uint16_t value, bool reversed) {
  if(cpu->write_word && cpu->write_word(cpu->mem, adrl, adrh, value, reversed))
    return;
  if(reversed) {
    interp816_write(cpu, adrh, value >> 8);
    interp816_write(cpu, adrl, value & 0xff);
  } else {
    interp816_write(cpu, adrl, value & 0xff);
    interp816_write(cpu, adrh, value >> 8);
  }
}


// addressing modes

/* An immediate operand at low (and high, 0 for one byte) is about to be read:
 * substitute a mod's operand for the instruction that owns it, if any. */
static void interp816_noteImm(Interp816* cpu, uint32_t low, uint32_t high) {
  uint16_t value;
  if(s_operand_override && s_operand_override((low & 0xff0000) | ((low - 1) & 0xffff), &value)) {
    s_imm.cpu = cpu; s_imm.lo = low; s_imm.hi = high ? high : 0xffffffffu;
    s_imm.value = value;
  }
}

static uint32_t interp816_adrImm(Interp816* cpu, uint32_t* low, bool xFlag) {
  uint32_t high = 0;
  *low = (cpu->k << 16) | cpu->pc++;
  if(!((xFlag && cpu->xf) || (!xFlag && cpu->mf)))
    high = (cpu->k << 16) | cpu->pc++;
  interp816_noteImm(cpu, *low, high);
  return high;
}

/* Direct-page byte n (n may exceed 0xff: offset+index) of the original 6502 modes (dp,x dp,y (dp,x) (dp) (dp),y):
 * in emulation mode with DL == 0 the access wraps inside the page, otherwise in bank 0. The new modes ([dp], PEI)
 * never wrap in the page. */
static inline uint32_t interp816_dpAdr(const Interp816* cpu, uint32_t n) {
  if(cpu->e && (cpu->dp & 0xff) == 0) return (cpu->dp & 0xff00) | (n & 0xff);
  return (cpu->dp + n) & 0xffff;
}

static uint32_t interp816_adrDp(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  *low = (cpu->dp + adr) & 0xffff;
  return (cpu->dp + adr + 1) & 0xffff;
}

static uint32_t interp816_adrDpx(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  interp816_idle(cpu); // indexing
  *low = interp816_dpAdr(cpu, adr + cpu->x);
  return interp816_dpAdr(cpu, adr + cpu->x + 1u);
}

static uint32_t interp816_adrDpy(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  interp816_idle(cpu); // indexing
  *low = interp816_dpAdr(cpu, adr + cpu->y);
  return interp816_dpAdr(cpu, adr + cpu->y + 1u);
}

static uint32_t interp816_adrIdp(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  uint16_t pointer = interp816_readWord(cpu, interp816_dpAdr(cpu, adr), interp816_dpAdr(cpu, adr + 1u));
  *low = (cpu->db << 16) + pointer;
  return ((cpu->db << 16) + pointer + 1) & 0xffffff;
}


static uint32_t interp816_adrIdy(Interp816* cpu, uint32_t* low, bool write) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  uint16_t pointer = interp816_readWord(cpu, interp816_dpAdr(cpu, adr), interp816_dpAdr(cpu, adr + 1u));
  bool crossed = (pointer >> 8) != ((pointer + cpu->y) >> 8);
  // W65C816S cycle-table note 4: read penalty for X=0 OR crossing.
  // Store/RMW base cycles already include the unconditional indexing cycle.
  if(!write && (!cpu->xf || crossed)) cpu->cyclesUsed++;
  if(write || !cpu->xf || crossed) interp816_idle(cpu);
  *low = ((cpu->db << 16) + pointer + cpu->y) & 0xffffff;
  return ((cpu->db << 16) + pointer + cpu->y + 1) & 0xffffff;
}

static uint32_t interp816_adrIdl(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  uint32_t pointer = interp816_readWord(cpu, (cpu->dp + adr) & 0xffff, (cpu->dp + adr + 1) & 0xffff);
  pointer |= interp816_read(cpu, (cpu->dp + adr + 2) & 0xffff) << 16;
  *low = pointer;
  return (pointer + 1) & 0xffffff;
}

static uint32_t interp816_adrIly(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  if(cpu->dp & 0xff) { cpu->cyclesUsed++; interp816_idle(cpu); } // dpr not 0: 1 extra cycle
  uint32_t pointer = interp816_readWord(cpu, (cpu->dp + adr) & 0xffff, (cpu->dp + adr + 1) & 0xffff);
  pointer |= interp816_read(cpu, (cpu->dp + adr + 2) & 0xffff) << 16;
  *low = (pointer + cpu->y) & 0xffffff;
  return (pointer + cpu->y + 1) & 0xffffff;
}

static uint32_t interp816_adrSr(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  interp816_idle(cpu);
  *low = (cpu->sp + adr) & 0xffff;
  return (cpu->sp + adr + 1) & 0xffff;
}

static uint32_t interp816_adrIsy(Interp816* cpu, uint32_t* low) {
  uint8_t adr = interp816_readOpcode(cpu);
  interp816_idle(cpu);
  uint16_t pointer = interp816_readWord(cpu, (cpu->sp + adr) & 0xffff, (cpu->sp + adr + 1) & 0xffff);
  interp816_idle(cpu);
  *low = ((cpu->db << 16) + pointer + cpu->y) & 0xffffff;
  return ((cpu->db << 16) + pointer + cpu->y + 1) & 0xffffff;
}

static uint32_t interp816_adrAbs(Interp816* cpu, uint32_t* low) {
  uint16_t adr = interp816_readOpcodeWord(cpu);
  *low = (cpu->db << 16) + adr;
  return ((cpu->db << 16) + adr + 1) & 0xffffff;
}

static uint32_t interp816_adrAbx(Interp816* cpu, uint32_t* low, bool write) {
  uint16_t adr = interp816_readOpcodeWord(cpu);
  bool crossed = (adr >> 8) != ((adr + cpu->x) >> 8);
  if(!write && (!cpu->xf || crossed)) cpu->cyclesUsed++;
  if(write || !cpu->xf || crossed) interp816_idle(cpu);
  *low = ((cpu->db << 16) + adr + cpu->x) & 0xffffff;
  return ((cpu->db << 16) + adr + cpu->x + 1) & 0xffffff;
}

static uint32_t interp816_adrAby(Interp816* cpu, uint32_t* low, bool write) {
  uint16_t adr = interp816_readOpcodeWord(cpu);
  bool crossed = (adr >> 8) != ((adr + cpu->y) >> 8);
  if(!write && (!cpu->xf || crossed)) cpu->cyclesUsed++;
  if(write || !cpu->xf || crossed) interp816_idle(cpu);
  *low = ((cpu->db << 16) + adr + cpu->y) & 0xffffff;
  return ((cpu->db << 16) + adr + cpu->y + 1) & 0xffffff;
}

static uint32_t interp816_adrAbl(Interp816* cpu, uint32_t* low) {
  uint32_t adr = interp816_readOpcodeWord(cpu);
  adr |= interp816_readOpcode(cpu) << 16;
  *low = adr;
  return (adr + 1) & 0xffffff;
}

static uint32_t interp816_adrAlx(Interp816* cpu, uint32_t* low) {
  uint32_t adr = interp816_readOpcodeWord(cpu);
  adr |= interp816_readOpcode(cpu) << 16;
  *low = (adr + cpu->x) & 0xffffff;
  return (adr + cpu->x + 1) & 0xffffff;
}

static uint16_t interp816_adrIax(Interp816* cpu) {
  uint16_t adr = interp816_readOpcodeWord(cpu);
  interp816_idle(cpu);
  return interp816_readWord(cpu, (cpu->k << 16) | ((adr + cpu->x) & 0xffff), (cpu->k << 16) | ((adr + cpu->x + 1) & 0xffff));
}

/* ---- The cycles of the instruction about to run, known before it runs (interp816_decodeStart) ----
 * What the producer of the S-CPU's queue needs at an instruction's START (designs/interpreter-queue.md): the dynamic extras that
 * pick the instruction's cycle shape (aot_cycle_shapes: D.l != 0, an index crossing a page, a taken branch) and the bus addresses
 * of its data and stack accesses, from the registers and the operand bytes alone. Pointers (dp), [dp] (sr),y ... are read
 * through the caller's peek, which has no side effects; a byte it cannot give declines the instruction. The address rules are
 * the interp816_adr* functions above (they share interp816_dpAdr), and a test runs every opcode against interp816's own bus
 * cycles on random state (tests/interp816/decode_start_test.c). */
enum {
  D_NONE, D_DECLINE, D_R, D_MV, D_DP, D_DPX, D_DPY, D_IDP, D_IDX, D_IDY, D_IDL, D_ILY, D_ISY, D_SR, D_ABS, D_ABX, D_ABY, D_ABL,
  D_ALX, D_IND, D_IAX, D_IAL, D_PEI, D_JSR, D_JSL, D_JSRIAX, D_RTI, D_RTL, D_PUSH1, D_PUSHN2, D_PULL1, D_PULLN1, D_PULLN2,
  D_PULL2, D_PHM, D_PHX, D_PLM, D_PLX
};
static const uint8_t s_decodeClass[256] = {
  D_DECLINE, D_IDX, D_DECLINE, D_SR, D_DP, D_DP, D_DP, D_IDL, D_PUSH1, D_NONE, D_NONE, D_PUSHN2, D_ABS, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_DP, D_DPX, D_DPX, D_ILY, D_NONE, D_ABY, D_NONE, D_NONE, D_ABS, D_ABX, D_ABX, D_ALX,
  D_JSR, D_IDX, D_JSL, D_SR, D_DP, D_DP, D_DP, D_IDL, D_PULL1, D_NONE, D_NONE, D_PULLN2, D_ABS, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_DPX, D_DPX, D_DPX, D_ILY, D_NONE, D_ABY, D_NONE, D_NONE, D_ABX, D_ABX, D_ABX, D_ALX,
  D_RTI, D_IDX, D_NONE, D_SR, D_MV, D_DP, D_DP, D_IDL, D_PHM, D_NONE, D_NONE, D_PUSH1, D_NONE, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_MV, D_DPX, D_DPX, D_ILY, D_NONE, D_ABY, D_PHX, D_NONE, D_NONE, D_ABX, D_ABX, D_ALX,
  D_PULL2, D_IDX, D_PUSHN2, D_SR, D_DP, D_DP, D_DP, D_IDL, D_PLM, D_NONE, D_NONE, D_RTL, D_IND, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_DPX, D_DPX, D_DPX, D_ILY, D_NONE, D_ABY, D_PLX, D_NONE, D_IAX, D_ABX, D_ABX, D_ALX,
  D_R, D_IDX, D_NONE, D_SR, D_DP, D_DP, D_DP, D_IDL, D_NONE, D_NONE, D_NONE, D_PUSH1, D_ABS, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_DPX, D_DPX, D_DPY, D_ILY, D_NONE, D_ABY, D_NONE, D_NONE, D_ABS, D_ABX, D_ABX, D_ALX,
  D_NONE, D_IDX, D_NONE, D_SR, D_DP, D_DP, D_DP, D_IDL, D_NONE, D_NONE, D_NONE, D_PULLN1, D_ABS, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_DPX, D_DPX, D_DPY, D_ILY, D_NONE, D_ABY, D_NONE, D_NONE, D_ABX, D_ABX, D_ABY, D_ALX,
  D_NONE, D_IDX, D_NONE, D_SR, D_DP, D_DP, D_DP, D_IDL, D_NONE, D_NONE, D_NONE, D_DECLINE, D_ABS, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_PEI, D_DPX, D_DPX, D_ILY, D_NONE, D_ABY, D_PHX, D_DECLINE, D_IAL, D_ABX, D_ABX, D_ALX,
  D_NONE, D_IDX, D_NONE, D_SR, D_DP, D_DP, D_DP, D_IDL, D_NONE, D_NONE, D_NONE, D_NONE, D_ABS, D_ABS, D_ABS, D_ABL,
  D_R, D_IDY, D_IDP, D_ISY, D_PUSHN2, D_DPX, D_DPX, D_ILY, D_NONE, D_ABY, D_PLX, D_NONE, D_JSRIAX, D_ABX, D_ABX, D_ALX,
};

typedef struct { const Interp816 *c; Interp816PeekFn peek; void *ctx; Interp816Decode *d; uint16_t s; } DecodeCtx;
static bool decode_byte(const DecodeCtx *x, unsigned i, uint8_t *v) {
  return x->peek(x->ctx, ((uint32_t)x->c->k << 16) | (uint16_t)(x->c->pc + i), v);
}
static bool decode_peek16(const DecodeCtx *x, uint32_t lo, uint32_t hi, uint16_t *v) {
  uint8_t l, h;
  if (!x->peek(x->ctx, lo, &l) || !x->peek(x->ctx, hi, &h)) return false;
  *v = (uint16_t)(l | (h << 8));
  return true;
}
/* stack accesses: a push writes at S then lowers it, a pull raises it then reads; the original 6502 forms keep S in page 1 in
 * emulation mode at each step, the 65816 additions (n) only when the instruction ends (interp816_stackFixE) */
static void decode_stack(DecodeCtx *x, bool pull, bool native) {
  uint16_t *s = &x->s;
  const bool wrap = x->c->e && !native;
  if (pull) { (*s)++; if (wrap) *s = (uint16_t)((*s & 0xff) | 0x100); x->d->stack[x->d->n_stack++].lo = *s; }
  else { x->d->stack[x->d->n_stack++].lo = *s; (*s)--; if (wrap) *s = (uint16_t)((*s & 0xff) | 0x100); }
}

bool interp816_decodeStart(const Interp816 *c, Interp816PeekFn peek, void *ctx, uint8_t *opcode, Interp816Decode *d) {
  DecodeCtx x = { c, peek, ctx, d, c->sp };
  uint8_t op, b0 = 0, b1 = 0, b2 = 0;
  memset(d, 0, sizeof *d);
  if (!decode_byte(&x, 0, &op)) return false;
  *opcode = op;
  const unsigned cls = s_decodeClass[op];
  if (cls == D_DECLINE) return false;
  const uint32_t db = (uint32_t)c->db << 16;
  const bool dl = (c->dp & 0xff) != 0;
  Interp816Access t = { 0, 0 };   /* the target of the addressing mode, where the instruction has one */
  bool has_t = false;
  unsigned np = 0;               /* pointer reads before the target */
#define NEED(n) do { if ((n) >= 1 && !decode_byte(&x, 1, &b0)) return false; if ((n) >= 2 && !decode_byte(&x, 2, &b1)) return false; \
                     if ((n) >= 3 && !decode_byte(&x, 3, &b2)) return false; } while (0)
  switch (cls) {
  case D_NONE: break;
  case D_R: {
    bool take;
    switch (op) {
      case 0x10: take = !c->n; break; case 0x30: take = c->n; break;
      case 0x50: take = !c->v; break; case 0x70: take = c->v; break;
      case 0x90: take = !c->c; break; case 0xb0: take = c->c; break;
      case 0xd0: take = !c->z; break; case 0xf0: take = c->z; break;
      default: take = true; break;
    }
    if (take) {
      d->extras |= INTERP816_X_TAKEN;
      /* emulation mode: a taken branch onto another page costs one more cycle (INTERP816_X_CROSS) */
      NEED(1);
      if (c->e && (uint8_t)((uint16_t)(c->pc + 2u) >> 8) != (uint8_t)((uint16_t)(c->pc + 2u + (int8_t)b0) >> 8)) d->extras |= INTERP816_X_CROSS;
    }
    break;
  }
  case D_MV: NEED(2); d->data[0].lo = ((uint32_t)b1 << 16) | c->x; d->data[1].lo = ((uint32_t)b0 << 16) | c->y; np = 2; break;
  case D_DP: case D_PEI: NEED(1); if (dl) d->extras |= INTERP816_X_DL;
    t.lo = (c->dp + b0) & 0xffffu; t.hi = (c->dp + b0 + 1u) & 0xffffu; has_t = true; break;
  case D_DPX: NEED(1); if (dl) d->extras |= INTERP816_X_DL;
    t.lo = interp816_dpAdr(c, b0 + c->x); t.hi = interp816_dpAdr(c, b0 + c->x + 1u); has_t = true; break;
  case D_DPY: NEED(1); if (dl) d->extras |= INTERP816_X_DL;
    t.lo = interp816_dpAdr(c, b0 + c->y); t.hi = interp816_dpAdr(c, b0 + c->y + 1u); has_t = true; break;
  case D_IDP: case D_IDY: {
    NEED(1); if (dl) d->extras |= INTERP816_X_DL;
    uint16_t p;
    d->data[0].lo = interp816_dpAdr(c, b0); d->data[0].hi = interp816_dpAdr(c, b0 + 1u);
    if (!decode_peek16(&x, d->data[0].lo, d->data[0].hi, &p)) return false;
    np = 1; has_t = true;
    if (cls == D_IDP) { t.lo = db + p; t.hi = (db + p + 1) & 0xffffff; }
    else {
      if ((p >> 8) != (unsigned)((p + c->y) >> 8)) d->extras |= INTERP816_X_CROSS;
      t.lo = (db + p + c->y) & 0xffffff; t.hi = (db + p + c->y + 1) & 0xffffff;
    }
    break;
  }
  case D_IDX: {
    NEED(1); if (dl) d->extras |= INTERP816_X_DL;
    uint32_t pl = interp816_dpAdr(c, b0 + c->x), ph = interp816_dpAdr(c, b0 + c->x + 1u);
    if (c->e && dl) { pl = (uint16_t)(c->dp + b0 + c->x); ph = (uint16_t)(c->dp + b0 + c->x + 1u); }   /* bsnes v115 readDirect: the 16-bit sums (as the bsnes variant's adrIdx) */
    uint16_t p;
    d->data[0].lo = pl; d->data[0].hi = ph;
    if (!decode_peek16(&x, pl, ph, &p)) return false;
    np = 1; has_t = true;
    t.lo = db + p; t.hi = (db + p + 1) & 0xffffff;
    break;
  }
  case D_IDL: case D_ILY: {
    NEED(1); if (dl) d->extras |= INTERP816_X_DL;
    uint16_t p; uint8_t pb;
    d->data[0].lo = (c->dp + b0) & 0xffff; d->data[0].hi = (c->dp + b0 + 1) & 0xffff;
    d->data[1].lo = (c->dp + b0 + 2) & 0xffff;
    if (!decode_peek16(&x, d->data[0].lo, d->data[0].hi, &p) || !peek(ctx, d->data[1].lo, &pb)) return false;
    const uint32_t ptr = p | ((uint32_t)pb << 16), y = cls == D_ILY ? c->y : 0u;
    np = 2; has_t = true;
    t.lo = (ptr + y) & 0xffffff; t.hi = (ptr + y + 1) & 0xffffff;
    break;
  }
  case D_SR: NEED(1); t.lo = (c->sp + b0) & 0xffff; t.hi = (c->sp + b0 + 1) & 0xffff; has_t = true; break;
  case D_ISY: {
    NEED(1);
    uint16_t p;
    d->data[0].lo = (c->sp + b0) & 0xffff; d->data[0].hi = (c->sp + b0 + 1) & 0xffff;
    if (!decode_peek16(&x, d->data[0].lo, d->data[0].hi, &p)) return false;
    np = 1; has_t = true;
    t.lo = (db + p + c->y) & 0xffffff; t.hi = (db + p + c->y + 1) & 0xffffff;
    break;
  }
  case D_ABS: case D_ABX: case D_ABY: {
    NEED(2);
    const uint16_t a = (uint16_t)(b0 | (b1 << 8));
    const unsigned idx = cls == D_ABX ? c->x : cls == D_ABY ? c->y : 0u;
    if (cls != D_ABS && (a >> 8) != (unsigned)((a + idx) >> 8)) d->extras |= INTERP816_X_CROSS;
    t.lo = (db + a + idx) & 0xffffff; t.hi = (db + a + idx + 1) & 0xffffff; has_t = true;
    break;
  }
  case D_ABL: case D_ALX: {
    NEED(3);
    const uint32_t a = b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16), idx = cls == D_ALX ? c->x : 0u;
    t.lo = (a + idx) & 0xffffff; t.hi = (a + idx + 1) & 0xffffff; has_t = true;
    break;
  }
  case D_IND: case D_IAL: {
    NEED(2);
    const uint16_t a = (uint16_t)(b0 | (b1 << 8));
    d->data[0].lo = a; d->data[0].hi = (a + 1) & 0xffff; np = 1;
    if (cls == D_IAL) { d->data[1].lo = (a + 2) & 0xffff; np = 2; }
    break;
  }
  case D_IAX: case D_JSRIAX: {
    NEED(2);
    const uint16_t a = (uint16_t)(b0 | (b1 << 8));
    d->data[0].lo = ((uint32_t)c->k << 16) | ((a + c->x) & 0xffff); d->data[0].hi = ((uint32_t)c->k << 16) | ((a + c->x + 1) & 0xffff);
    np = 1;
    break;
  }
  default: break;
  }
#undef NEED
  /* the data accesses after the pointers all touch the target (a read-modify-write reads then writes it) */
  if (has_t) for (unsigned i = np; i < INTERP816_DECODE_DATA; i++) d->data[i] = t;
  d->n_ptr = (uint8_t)np;
  switch (cls) {   /* the stack accesses, in program order */
  case D_PUSH1: decode_stack(&x, false, false); break;
  case D_PUSHN2: decode_stack(&x, false, true); decode_stack(&x, false, true); break;
  case D_PULL1: decode_stack(&x, true, false); break;
  case D_PULLN1: decode_stack(&x, true, true); break;
  case D_PULLN2: decode_stack(&x, true, true); decode_stack(&x, true, true); break;
  case D_PULL2: decode_stack(&x, true, false); decode_stack(&x, true, false); break;
  case D_JSR: decode_stack(&x, false, false); decode_stack(&x, false, false); break;
  case D_JSL: decode_stack(&x, false, true); decode_stack(&x, false, true); decode_stack(&x, false, true); break;
  case D_JSRIAX: decode_stack(&x, false, true); decode_stack(&x, false, true); break;
  case D_PEI: decode_stack(&x, false, true); decode_stack(&x, false, true); break;
  case D_RTL: decode_stack(&x, true, true); decode_stack(&x, true, true); decode_stack(&x, true, true); break;
  case D_RTI: decode_stack(&x, true, false); decode_stack(&x, true, false); decode_stack(&x, true, false);
              if (!c->e) decode_stack(&x, true, false);
              break;
  case D_PHM: decode_stack(&x, false, false); if (!c->mf) decode_stack(&x, false, false); break;
  case D_PHX: decode_stack(&x, false, false); if (!c->xf) decode_stack(&x, false, false); break;
  case D_PLM: decode_stack(&x, true, false); if (!c->mf) decode_stack(&x, true, false); break;
  case D_PLX: decode_stack(&x, true, false); if (!c->xf) decode_stack(&x, true, false); break;
  default: break;
  }
  return true;
}

// opcode functions

static void interp816_and(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    cpu->a = (cpu->a & 0xff00) | ((cpu->a & value) & 0xff);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high);
    cpu->a &= value;
  }
  interp816_setZN(cpu, cpu->a, cpu->mf);
}

static void interp816_ora(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    cpu->a = (cpu->a & 0xff00) | ((cpu->a | value) & 0xff);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high);
    cpu->a |= value;
  }
  interp816_setZN(cpu, cpu->a, cpu->mf);
}

static void interp816_eor(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    cpu->a = (cpu->a & 0xff00) | ((cpu->a ^ value) & 0xff);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high);
    cpu->a ^= value;
  }
  interp816_setZN(cpu, cpu->a, cpu->mf);
}

static void interp816_adc(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    int result = 0;
    if(cpu->d) {
      result = (cpu->a & 0xf) + (value & 0xf) + cpu->c;
      if(result > 0x9) result = ((result + 0x6) & 0xf) + 0x10;
      result = (cpu->a & 0xf0) + (value & 0xf0) + result;
    } else {
      result = (cpu->a & 0xff) + value + cpu->c;
    }
    cpu->v = (cpu->a & 0x80) == (value & 0x80) && (value & 0x80) != (result & 0x80);
    if(cpu->d && result > 0x9f) result += 0x60;
    cpu->c = result > 0xff;
    cpu->a = (cpu->a & 0xff00) | (result & 0xff);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high);
    int result = 0;
    if(cpu->d) {
      result = (cpu->a & 0xf) + (value & 0xf) + cpu->c;
      if(result > 0x9) result = ((result + 0x6) & 0xf) + 0x10;
      result = (cpu->a & 0xf0) + (value & 0xf0) + result;
      if(result > 0x9f) result = ((result + 0x60) & 0xff) + 0x100;
      result = (cpu->a & 0xf00) + (value & 0xf00) + result;
      if(result > 0x9ff) result = ((result + 0x600) & 0xfff) + 0x1000;
      result = (cpu->a & 0xf000) + (value & 0xf000) + result;
    } else {
      result = cpu->a + value + cpu->c;
    }
    cpu->v = (cpu->a & 0x8000) == (value & 0x8000) && (value & 0x8000) != (result & 0x8000);
    if(cpu->d && result > 0x9fff) result += 0x6000;
    cpu->c = result > 0xffff;
    cpu->a = result;
  }
  interp816_setZN(cpu, cpu->a, cpu->mf);
}

static void interp816_sbc(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low) ^ 0xff;
    int result = 0;
    if(cpu->d) {
      result = (cpu->a & 0xf) + (value & 0xf) + cpu->c;
      if(result < 0x10) result = (result - 0x6) & ((result - 0x6 < 0) ? 0xf : 0x1f);
      result = (cpu->a & 0xf0) + (value & 0xf0) + result;
    } else {
      result = (cpu->a & 0xff) + value + cpu->c;
    }
    cpu->v = (cpu->a & 0x80) == (value & 0x80) && (value & 0x80) != (result & 0x80);
    if(cpu->d && result < 0x100) result -= 0x60;
    cpu->c = result > 0xff;
    cpu->a = (cpu->a & 0xff00) | (result & 0xff);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high) ^ 0xffff;
    int result = 0;
    if(cpu->d) {
      result = (cpu->a & 0xf) + (value & 0xf) + cpu->c;
      if(result < 0x10) result = (result - 0x6) & ((result - 0x6 < 0) ? 0xf : 0x1f);
      result = (cpu->a & 0xf0) + (value & 0xf0) + result;
      if(result < 0x100) result = (result - 0x60) & ((result - 0x60 < 0) ? 0xff : 0x1ff);
      result = (cpu->a & 0xf00) + (value & 0xf00) + result;
      if(result < 0x1000) result = (result - 0x600) & ((result - 0x600 < 0) ? 0xfff : 0x1fff);
      result = (cpu->a & 0xf000) + (value & 0xf000) + result;
    } else {
      result = cpu->a + value + cpu->c;
    }
    cpu->v = (cpu->a & 0x8000) == (value & 0x8000) && (value & 0x8000) != (result & 0x8000);
    if(cpu->d && result < 0x10000) result -= 0x6000;
    cpu->c = result > 0xffff;
    cpu->a = result;
  }
  interp816_setZN(cpu, cpu->a, cpu->mf);
}

static void interp816_cmp(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low) ^ 0xff;
    result = (cpu->a & 0xff) + value + 1;
    cpu->c = result > 0xff;
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high) ^ 0xffff;
    result = cpu->a + value + 1;
    cpu->c = result > 0xffff;
  }
  interp816_setZN(cpu, result, cpu->mf);
}

static void interp816_cpx(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->xf) {
    uint8_t value = interp816_read(cpu, low) ^ 0xff;
    result = (cpu->x & 0xff) + value + 1;
    cpu->c = result > 0xff;
  } else {
    cpu->cyclesUsed++; // x = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high) ^ 0xffff;
    result = cpu->x + value + 1;
    cpu->c = result > 0xffff;
  }
  interp816_setZN(cpu, result, cpu->xf);
}

static void interp816_cpy(Interp816* cpu, uint32_t low, uint32_t high) {
  int result = 0;
  if(cpu->xf) {
    uint8_t value = interp816_read(cpu, low) ^ 0xff;
    result = (cpu->y & 0xff) + value + 1;
    cpu->c = result > 0xff;
  } else {
    cpu->cyclesUsed++; // x = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high) ^ 0xffff;
    result = cpu->y + value + 1;
    cpu->c = result > 0xffff;
  }
  interp816_setZN(cpu, result, cpu->xf);
}

static void interp816_bit(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    uint8_t value = interp816_read(cpu, low);
    uint8_t result = (cpu->a & 0xff) & value;
    cpu->z = result == 0;
    cpu->n = value & 0x80;
    cpu->v = value & 0x40;
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    uint16_t value = interp816_readWord(cpu, low, high);
    uint16_t result = cpu->a & value;
    cpu->z = result == 0;
    cpu->n = value & 0x8000;
    cpu->v = value & 0x4000;
  }
}

static void interp816_lda(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    cpu->a = (cpu->a & 0xff00) | interp816_read(cpu, low);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    cpu->a = interp816_readWord(cpu, low, high);
  }
  interp816_setZN(cpu, cpu->a, cpu->mf);
}

static void interp816_ldx(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->xf) {
    cpu->x = interp816_read(cpu, low);
  } else {
    cpu->cyclesUsed++; // x = 0: 1 extra cycle
    cpu->x = interp816_readWord(cpu, low, high);
  }
  interp816_setZN(cpu, cpu->x, cpu->xf);
}

static void interp816_ldy(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->xf) {
    cpu->y = interp816_read(cpu, low);
  } else {
    cpu->cyclesUsed++; // x = 0: 1 extra cycle
    cpu->y = interp816_readWord(cpu, low, high);
  }
  interp816_setZN(cpu, cpu->y, cpu->xf);
}

static void interp816_sta(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    interp816_write(cpu, low, (uint8_t)cpu->a);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    interp816_writeWord(cpu, low, high, cpu->a, false);
  }
}

static void interp816_stx(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->xf) {
    interp816_write(cpu, low, (uint8_t)cpu->x);
  } else {
    cpu->cyclesUsed++; // x = 0: 1 extra cycle
    interp816_writeWord(cpu, low, high, cpu->x, false);
  }
}

static void interp816_sty(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->xf) {
    interp816_write(cpu, low, (uint8_t)cpu->y);
  } else {
    cpu->cyclesUsed++; // x = 0: 1 extra cycle
    interp816_writeWord(cpu, low, high, cpu->y, false);
  }
}

static void interp816_stz(Interp816* cpu, uint32_t low, uint32_t high) {
  if(cpu->mf) {
    interp816_write(cpu, low, 0);
  } else {
    cpu->cyclesUsed++; // m = 0: 1 extra cycle
    interp816_writeWord(cpu, low, high, 0, false);
  }
}

/* ── behavior variants (spec 6.2g, 6.2i, behavior_variant.h) ──────────────────────────────────────────────────────────────────────
 * interp816_behavior_<variant>.inc holds the functions whose behavior differs between execution models (a non-bsnes variant overrides only what it differs
 * in, the rest is the bsnes definition, included after it); interp816_core.inc is the shared core that calls them, compiled once per variant into
 * interp816_runOpcode_<variant>, interp816_replayOpcode_<variant> and what they call. The ops table picks the variant when the CPU is created. */
#if BV_HAVE_BSNES
#define I816_V(n) interp816_##n##_bsnes
#include "interp816_behavior_bsnes.inc"
#include "interp816_core.inc"
#undef I816_V
static const Interp816Ops s_interp816_ops_bsnes = { "bsnes", interp816_runOpcode_bsnes, interp816_replayOpcode_bsnes, interp816_entryEndsWait_bsnes };
#endif
#if BV_HAVE_MESENCE
#define I816_V(n) interp816_##n##_mesence
#include "interp816_behavior_mesence.inc"
#include "interp816_core.inc"
#undef I816_V
static const Interp816Ops s_interp816_ops_mesence = { "mesence", interp816_runOpcode_mesence, interp816_replayOpcode_mesence, interp816_entryEndsWait_mesence };
#endif

/* The variant the behavior axis names, chosen once at init (a pinned build has one: bv_note_pinned says so when the other is asked for). The fpga model has no
 * S-CPU behavior differences of its own here: it uses the bsnes variant. */
static const Interp816Ops *interp816_select_ops(void) {
  const SnesBehaviorRef want = snes_behavior_ref();
#if BV_HAVE_BSNES && BV_HAVE_MESENCE
  return want == SNES_BEHAVIOR_MESENCE ? &s_interp816_ops_mesence : &s_interp816_ops_bsnes;
#elif BV_HAVE_MESENCE
  bv_note_pinned("interp816", want);
  return &s_interp816_ops_mesence;
#else
  bv_note_pinned("interp816", want);
  return &s_interp816_ops_bsnes;
#endif
}

/* A CPU made without interp816_init (a zeroed or copied struct on a caller's stack, a test fixture, a dump tool) has no table yet: it takes the variant the behavior
 * axis names on first use, so every existing way of making one works unchanged. */
static inline const Interp816Ops *interp816_ops_of(Interp816* cpu) {
  if(__builtin_expect(cpu->ops == NULL, 0)) cpu->ops = interp816_select_ops();
  return cpu->ops;
}
int interp816_runOpcode(Interp816* cpu) { return interp816_ops_of(cpu)->run(cpu); }
bool interp816_entry_ends_wait(Interp816* cpu) { return interp816_ops_of(cpu)->entry_ends_wait(); }
int interp816_replayOpcode(Interp816* cpu) { return interp816_ops_of(cpu)->replay(cpu); }
